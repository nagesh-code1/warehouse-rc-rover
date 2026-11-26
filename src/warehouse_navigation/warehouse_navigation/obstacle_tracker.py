#!/usr/bin/env python3
"""Dynamic obstacle tracker and safety supervisor (one instance per robot, in the robot namespace).

    scan + scan_rear + TF(map->base_link) -> tracks -> safety zone -> /<robot>/safety -> cmd_vel_gate

The only inputs are the robot's own sensors, its localisation, odometry and Nav2 plan.  This node never subscribes
to simulator ground truth.  Other robots are not special-cased: they appear as ``unknown`` obstacles.
"""
import math
from typing import List, Optional, Set, Tuple

import rclpy
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

from warehouse_common import layout as L
from warehouse_common import safety as S
from warehouse_common import tracking as T
from warehouse_robot_interfaces.msg import SafetyState, TrackedObstacle, WarehouseEvent

TICK_PERIOD = 0.2             # s, 5 Hz keeps the CPU load small on an 8 GB VM
SCAN_MAX_AGE = 0.6            # s
FRONT_LIDAR_X, REAR_LIDAR_X = 0.25, -0.25
MAX_YIELD_TIME = 12.0         # s, a junction is never blocked for ever by somebody standing near it


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ObstacleTracker(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_tracker")
        self.robot = self.get_namespace().strip("/") or "robot1"
        self.cfg = self.load_config()
        self.static_map = T.StaticMap(L.zone_footprint_rects())
        self.tracker = T.MultiTargetTracker()
        self.zone_filter = S.ZoneFilter(float(self.declare_parameter("zone_hold", 1.0).value))
        self.replan = S.ReplanMonitor(float(self.declare_parameter("wait_before_replan", 6.0).value),
                                      float(self.declare_parameter("replan_cooldown", 10.0).value))
        self.front: Optional[Tuple[LaserScan, float]] = None
        self.rear: Optional[Tuple[LaserScan, float]] = None
        self.speed = 0.0
        self.path: List[Tuple[float, float]] = []
        self.announced: Set[int] = set()
        self.last_zone = S.CLEAR
        self.yielding_since: Optional[float] = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.safety_pub = self.create_publisher(SafetyState, "safety", 10)
        self.event_pub = self.create_publisher(WarehouseEvent, "/warehouse/events", 50)
        self.clear_global = self.create_client(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap")
        self.clear_local = self.create_client(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap")
        self.create_subscription(LaserScan, "scan", self.on_front, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan_rear", self.on_rear, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(Path, "plan", self.on_plan, 5)
        self.create_timer(TICK_PERIOD, self.tick)
        self.get_logger().info(f"obstacle_tracker for {self.robot} ready")

    def load_config(self) -> S.SafetyConfig:
        base = S.SafetyConfig()

        def distances(prefix: str, zone: S.ZoneDistances) -> S.ZoneDistances:
            return S.ZoneDistances(*(float(self.declare_parameter(f"{prefix}_{n}", v).value) for n, v in
                                     (("warning", zone.warning), ("caution", zone.caution), ("stop", zone.stop))))

        return S.SafetyConfig(worker=distances("worker", base.worker), forklift=distances("forklift", base.forklift),
                              unknown=distances("unknown", base.unknown),
                              hysteresis=float(self.declare_parameter("hysteresis", base.hysteresis).value),
                              ttc_stop=float(self.declare_parameter("ttc_stop", base.ttc_stop).value),
                              ttc_caution=float(self.declare_parameter("ttc_caution", base.ttc_caution).value))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs
    def on_front(self, msg: LaserScan) -> None:
        self.front = (msg, self.now())

    def on_rear(self, msg: LaserScan) -> None:
        self.rear = (msg, self.now())

    def on_odom(self, msg: Odometry) -> None:
        self.speed = msg.twist.twist.linear.x

    def on_plan(self, msg: Path) -> None:
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses[::4]]

    def robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except tf2_ros.TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def scan_points(self, pose: Tuple[float, float, float], now: float) -> List[T.Point]:
        x, y, yaw = pose
        points: List[T.Point] = []
        for entry, offset, turn in ((self.front, FRONT_LIDAR_X, 0.0), (self.rear, REAR_LIDAR_X, math.pi)):
            if entry is None or now - entry[1] > SCAN_MAX_AGE:
                continue
            scan = entry[0]
            sensor = (x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw + turn)
            points += T.scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                       scan.range_max, sensor)
        return points

    # ------------------------------------------------------------------ events
    def event(self, category: str, severity: str, detail: str, value: float = 0.0) -> None:
        e = WarehouseEvent()
        e.stamp = self.get_clock().now().to_msg()
        e.category, e.severity, e.robot_id, e.detail, e.value = category, severity, self.robot, detail, float(value)
        self.event_pub.publish(e)

    def announce_tracks(self, tracks: List[T.Track], motion: S.RobotMotion) -> None:
        alive = {t.track_id for t in tracks}
        self.announced &= alive
        for track in tracks:
            dist = math.hypot(track.x - motion.x, track.y - motion.y)
            limit = self.cfg.forklift.warning if track.obstacle_type == T.FORKLIFT else self.cfg.worker.warning
            if track.track_id in self.announced or track.obstacle_type == T.UNKNOWN or dist > limit:
                continue
            self.announced.add(track.track_id)
            self.event("obstacle_detected", "info", f"{self.robot} detected {track.obstacle_type} at {dist:.1f} m", dist)

    def announce_zone(self, zone: str, decision: S.SafetyDecision) -> None:
        if zone == self.last_zone:
            return
        rising = S.zone_rank(zone) > S.zone_rank(self.last_zone)
        what = decision.nearest_type or "obstacle"
        if zone == S.STOP:
            self.event("obstacle_wait", "warn", f"{self.robot} stopped for {what} at {decision.nearest_distance:.2f} m",
                       decision.nearest_distance)
        elif rising:
            self.event("speed_reduced", "info", f"{self.robot} slowed to {self.cfg.speed_scales[zone]:.0%} ({what}, "
                       f"{zone})", self.cfg.speed_scales[zone])
        elif zone == S.CLEAR:
            self.event("obstacle_cleared", "info", f"{self.robot} path clear, resuming normal speed")
        self.last_zone = zone

    def apply_intersection_rule(self, tracks: List[T.Track], motion: S.RobotMotion, zone: str, now: float) -> str:
        if not S.must_yield_at_intersection(tracks, motion, self.cfg):
            self.yielding_since = None
            return zone
        if self.yielding_since is None:
            self.yielding_since = now
            self.event("intersection_wait", "info", f"{self.robot} yielding at the junction near "
                       f"({motion.x:.1f}, {motion.y:.1f})")
        return S.STOP if now - self.yielding_since < MAX_YIELD_TIME else zone

    def request_replan(self, blocked_id: int) -> None:
        for client in (self.clear_global, self.clear_local):
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
        # the robot agent reports the replan itself (dynamic_replan), so one replan is never counted twice
        self.event("path_blocked", "warn", f"{self.robot} path blocked by track {blocked_id}: costmaps cleared", blocked_id)

    # ------------------------------------------------------------------ main loop
    def tick(self) -> None:
        now = self.now()
        pose = self.robot_pose()
        if pose is None:
            return                                          # no safety message: the gate holds the robot
        motion = S.RobotMotion(pose[0], pose[1], pose[2], self.speed)
        clusters = T.detect(self.scan_points(pose, now), self.static_map, (pose[0], pose[1]))
        tracks = self.tracker.update(clusters, now)
        decision = S.evaluate(tracks, motion, self.cfg, self.zone_filter.zone)
        zone = self.zone_filter.update(decision.zone, now)
        zone = self.apply_intersection_rule(tracks, motion, zone, now)
        blocked = S.path_blocked(tracks, motion, self.path, self.cfg) if self.path else None
        if self.replan.update(blocked is not None and zone == S.STOP, now):
            self.request_replan(blocked)
        self.announce_tracks(tracks, motion)
        self.announce_zone(zone, decision)
        self.publish(zone, decision, blocked is not None, tracks, now)

    def publish(self, zone: str, decision: S.SafetyDecision, blocked: bool, tracks: List[T.Track], now: float) -> None:
        msg = SafetyState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robot_id, msg.zone, msg.speed_scale = self.robot, zone, float(self.cfg.speed_scales[zone])
        msg.path_blocked = blocked
        msg.nearest_type, msg.nearest_distance = decision.nearest_type, float(decision.nearest_distance)
        msg.time_to_collision = float(decision.time_to_collision)
        for track in tracks:
            o = TrackedObstacle()
            o.track_id, o.obstacle_type = int(track.track_id), track.obstacle_type
            o.x, o.y, o.vx, o.vy = float(track.x), float(track.y), float(track.vx), float(track.vy)
            o.heading, o.width, o.confidence = float(track.heading), float(track.width), float(track.confidence)
            o.age_since_seen = float(max(0.0, now - track.t_seen))
            msg.obstacles.append(o)
        self.safety_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
