#!/usr/bin/env python3
"""Robot agent: the state machine of one mobile manipulator (runs in the robot's namespace).

For every order the agent
   1. requests the aisle zones it needs from the traffic manager (atomic, queued, waits at its bay)
   2. drives to the shelf pick pose with Nav2 (with navigation recovery)
   3. aligns, locks the base and picks the item with the arm (physics grasp)
   4. leaves the aisle (zones are released progressively as it clears them)
   5. reserves a packing station, drives to it, places the item, verifies the delivery
   6. only then reports the order COMPLETED and returns to its bay

Between orders the robot charges when it has to (energy_mixin.py).  Navigation and traffic decisions use the AMCL pose.

States: IDLE ASSIGNED NAVIGATING_TO_SHELF WAITING_FOR_AISLE POSITIONING_FOR_PICKUP PICKING
        NAVIGATING_TO_PACKING WAITING_FOR_PACKING DROPPING COMPLETED RECOVERING FAULTED
        WAITING_FOR_CHARGER NAVIGATING_TO_CHARGER DOCKING CHARGING UNDOCKING
Transitions are validated against ALLOWED; an illegal transition is a bug and puts the robot in FAULTED.
"""
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
from rclpy.time import Time
from std_msgs.msg import Bool, String

from ament_index_python.packages import get_package_share_directory

from warehouse_common import align as AL
from warehouse_common import layout as L
from warehouse_common import routes as RT
from warehouse_robot_interfaces.action import PickPlace
from warehouse_robot_interfaces.msg import (EntityPoses, Order, OrderUpdate, RobotStatus, TrafficCommand,
                                            TrafficState, WarehouseEvent)
from warehouse_robot_interfaces.srv import AssignOrder, ReleaseResources, RequestResources

from .agent_types import (ALLOWED, ASSIGNED, BatteryInterrupt, COMPLETED, DROPPING, FAULTED, IDLE, NAV_PACK, NAV_SHELF,
                          OrderAbort, PICKING, POSITIONING, RECOVERING, TaskFailed, WAIT_AISLE, WAIT_PACK, yaw_of)
from .energy_mixin import EnergyMixin

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

MAX_HOLD_PER_TRIP = 120.0     # s a robot may wait for people / forklifts on one trip before it counts as failed
HOLD_CLEAR_SETTLE = 1.5       # s the way must stay clear before the goal is re-sent
WAYPOINT_RADIUS = 0.45        # the next leg starts this far before a corridor waypoint, so the robot keeps rolling
WAYPOINT_TRIES = 3


class RobotAgent(EnergyMixin, Node):
    def __init__(self) -> None:
        super().__init__("robot_agent")
        self.robot = self.get_namespace().strip("/") or "robot1"
        for name, default in (("max_queue", 2), ("nav_attempts", 4), ("stall_timeout", 30.0),
                              ("nav_timeout", 150.0), ("aisle_swap_after", 45.0),
                              ("station_switch_after", 30.0), ("fault_cooldown", 40.0),
                              ("max_order_attempts", 3), ("direct_route_wait", 8.0),
                              ("flexible_station", True)):
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value          # noqa: E731
        self.max_queue, self.nav_attempts = int(g("max_queue")), int(g("nav_attempts"))
        self.stall_timeout, self.nav_timeout = float(g("stall_timeout")), float(g("nav_timeout"))
        self.aisle_swap_after, self.station_switch_after = float(g("aisle_swap_after")), float(g("station_switch_after"))
        self.fault_cooldown = float(g("fault_cooldown"))
        self.direct_route_wait = float(g("direct_route_wait"))
        self.flexible_station = bool(g("flexible_station"))   # deliver to the nearest free packing station
        self.transit_target_x: Optional[float] = None    # corridor column the robot is driving to
        self.transit_entered = False
        self.prereserved_for = ""                        # order whose route was reserved while leaving a station
        self.bt_xml = ""
        try:
            self.bt_xml = get_package_share_directory("warehouse_navigation") + "/behavior_trees/warehouse_nav_to_pose.xml"
        except Exception:                                    # noqa: BLE001
            pass

        self.cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.state = IDLE
        self.queue: List[Order] = []
        self.order: Optional[Order] = None
        self.estop = False
        self.reset_flag = False
        self.revoked: Optional[List[str]] = None
        self.force_recover = False
        self.pose: Optional[Tuple[float, float, float]] = None
        # simulator pose, used ONLY for the final pick alignment: the shelf face looks the same along the aisle, so the
        # LiDAR can not measure the position along it.  Navigation, traffic and docking never read this value.
        self.reference_pose: Optional[Tuple[float, float, float]] = None
        self.speed = 0.0
        self.distance = 0.0
        self.tasks_completed = 0
        self.tasks_failed = 0
        self.healthy = True
        self.nav_status = "IDLE"
        self.arm_status = "UNKNOWN"
        self.gripper_status = "UNKNOWN"
        self.goal: Optional[Tuple[float, float, float]] = None
        self.destination = ""
        self.waiting_for = ""
        self.path_xy: List[float] = []
        self.exiting = False
        self.held: List[str] = []
        self.station_to_release: Optional[Tuple[str, Tuple[float, float]]] = None
        self.traffic: Optional[TrafficState] = None
        self.current_nav_handle = None
        self.current_pp_handle = None
        self.cur_station = ""

        # ------------------------------------------------------------ interfaces
        self.status_pub = self.create_publisher(RobotStatus, "status", 10)
        self.update_pub = self.create_publisher(OrderUpdate, "/warehouse/order_update", 20)
        self.event_pub = self.create_publisher(WarehouseEvent, "/warehouse/events", 50)
        self.restock_pub = self.create_publisher(String, "/warehouse/restock", 10)
        self.align_pub = self.create_publisher(Twist, "cmd_vel_nav", 10)      # goes through the cmd_vel gate
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_service(AssignOrder, "assign_order", self.on_assign, callback_group=self.cb)
        self.req_cli = self.create_client(RequestResources, "/traffic/request", callback_group=self.cb)
        self.rel_cli = self.create_client(ReleaseResources, "/traffic/release", callback_group=self.cb)
        self.nav_cli = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=self.cb)
        self.pp_cli = ActionClient(self, PickPlace, "pick_place", callback_group=self.cb)
        self.clear_local = self.create_client(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap",
                                              callback_group=self.cb)
        self.clear_global = self.create_client(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap",
                                               callback_group=self.cb)
        self.create_subscription(EntityPoses, "/warehouse/ground_truth", self.on_reference_pose, 10, callback_group=self.cb)
        self.create_subscription(Bool, "/warehouse/estop", self.on_estop, LATCHED, callback_group=self.cb)
        self.create_subscription(String, "/warehouse/reset", self.on_reset, 10, callback_group=self.cb)
        self.create_subscription(TrafficCommand, "/traffic/commands", self.on_traffic_cmd, 10, callback_group=self.cb)
        self.create_subscription(TrafficState, "/traffic/state", lambda m: setattr(self, "traffic", m), 10,
                                 callback_group=self.cb)
        self.create_subscription(String, "arm_status", lambda m: setattr(self, "arm_status", m.data), LATCHED,
                                 callback_group=self.cb)
        self.create_subscription(String, "gripper_status", lambda m: setattr(self, "gripper_status", m.data),
                                 LATCHED, callback_group=self.cb)
        self.create_subscription(Path, "plan", self.on_plan, 5, callback_group=self.cb)
        self.create_timer(0.5, self.publish_status, callback_group=self.cb)
        self.create_timer(0.5, self.monitor_resources, callback_group=self.cb)
        self.create_timer(0.1, self.update_pose, callback_group=self.cb)
        self.init_energy()
        self.worker = threading.Thread(target=self.work_loop, daemon=True)
        self.worker.start()
        self.get_logger().info(f"robot_agent {self.robot} ready")

    # ================================================================== utilities
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, secs: float) -> None:
        """Sleep in simulation time; raises OrderAbort on reset."""
        end = self.now() + secs
        last = self.now()
        while True:
            time.sleep(0.05)
            if self.reset_flag:
                raise OrderAbort("reset")
            t = self.now()
            if self.estop:
                end += t - last
            last = t
            if t >= end:
                return

    def set_state(self, new: str) -> None:
        with self.lock:
            if new == self.state:
                return
            if new not in ALLOWED.get(self.state, set()):
                msg = f"illegal state transition {self.state} -> {new}"
                self.get_logger().error(msg)
                raise RuntimeError(msg)
            self.get_logger().info(f"[{self.robot}] {self.state} -> {new}")
            self.state = new

    def event(self, category: str, severity: str, detail: str, value: float = 0.0, order_id: str = "") -> None:
        e = WarehouseEvent()
        e.stamp = self.get_clock().now().to_msg()
        e.category, e.severity, e.robot_id, e.detail, e.value = category, severity, self.robot, detail, float(value)
        e.order_id = order_id or (self.order.order_id if self.order else "")
        self.event_pub.publish(e)

    def update_order(self, status: str, reason: str = "", order_id: str = "") -> None:
        u = OrderUpdate()
        u.order_id = order_id or (self.order.order_id if self.order else "")
        u.status, u.robot_id, u.reason = status, self.robot, reason
        self.update_pub.publish(u)

    # ================================================================== subscriptions
    def on_reference_pose(self, msg: EntityPoses) -> None:
        for n, p in zip(msg.names, msg.poses):
            if n == self.robot:
                self.reference_pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def update_pose(self) -> None:
        """The robot's own estimate of where it is: AMCL (map -> base_link)."""
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except tf2_ros.TransformException:
            return
        self.pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def on_estop(self, msg: Bool) -> None:
        self.estop = msg.data

    def on_reset(self, msg: String) -> None:
        if msg.data == "begin":
            self.get_logger().warn(f"[{self.robot}] RESET requested")
            self.reset_flag = True
            with self.lock:
                self.queue.clear()
            for h in (self.current_nav_handle, self.current_pp_handle):
                if h is not None:
                    try:
                        h.cancel_goal_async()
                    except Exception:                       # noqa: BLE001
                        pass
        elif msg.data == "done":
            threading.Thread(target=self.finish_reset, daemon=True).start()

    def finish_reset(self) -> None:
        time.sleep(0.5)
        with self.lock:
            self.queue.clear()
            self.order = None
            self.state = IDLE
            self.nav_status = "IDLE"
            self.goal = None
            self.destination = ""
            self.waiting_for = ""
            self.held = []
            self.exiting = False
            self.station_to_release = None
            self.transit_target_x = None
            self.transit_entered = False
            self.prereserved_for = ""
            self.revoked = None
            self.healthy = True
            self.distance = 0.0
            self.reset_energy()
            self.tasks_completed = 0
            self.tasks_failed = 0
        self.reset_flag = False

    def on_traffic_cmd(self, msg: TrafficCommand) -> None:
        if msg.robot_id != self.robot:
            return
        if msg.command == "REVOKE":
            self.revoked = list(msg.resources)
            self.get_logger().warn(f"[{self.robot}] reservation revoked: {msg.resources} ({msg.reason})")
        elif msg.command == "RECOVER":
            self.force_recover = True

    def on_plan(self, msg: Path) -> None:
        pts = msg.poses[::max(1, len(msg.poses) // 25)]
        self.path_xy = [v for p in pts for v in (p.pose.position.x, p.pose.position.y)]

    # ================================================================== assignment
    def on_assign(self, req: AssignOrder.Request, res: AssignOrder.Response) -> AssignOrder.Response:
        o = req.order
        with self.lock:
            active = 1 if self.order is not None else 0
            if not self.healthy or self.state == FAULTED:
                res.accepted, res.reason = False, "robot faulted"
            elif self.reset_flag:
                res.accepted, res.reason = False, "resetting"
            elif self.refuses_new_work():
                res.accepted, res.reason = False, "needs charging"
            elif any(q.order_id == o.order_id for q in self.queue) or (self.order and self.order.order_id == o.order_id):
                res.accepted, res.reason = False, "duplicate"
            elif len(self.queue) + active >= self.max_queue:
                res.accepted, res.reason = False, "queue full"
            else:
                self.queue.append(o)
                res.accepted, res.reason = True, "ok"
        if res.accepted:
            self.event("order_assigned", "info", f"{o.order_id} -> {self.robot} ({o.item_name}, shelf {o.shelf_id})",
                       order_id=o.order_id)
        return res

    # ================================================================== status
    def publish_status(self) -> None:
        m = RobotStatus()
        m.stamp = self.get_clock().now().to_msg()
        m.robot_id, m.state = self.robot, self.state
        m.order_id = self.order.order_id if self.order else ""
        m.item_id = self.order.item_id if self.order else ""
        m.nav_status, m.arm_status, m.gripper_status = self.nav_status, self.arm_status, self.gripper_status
        m.destination = self.destination
        m.has_goal = self.goal is not None
        if self.goal:
            m.goal_x, m.goal_y, m.goal_yaw = self.goal
        if self.pose:
            m.x, m.y, m.yaw = self.pose
        m.speed = float(self.speed)
        self.fill_energy_status(m)
        m.distance_travelled = float(self.distance)
        m.tasks_completed, m.tasks_failed = self.tasks_completed, self.tasks_failed
        with self.lock:
            m.queue_length = len(self.queue) + (1 if self.order else 0)
            m.queued_orders = [q.order_id for q in self.queue]
        m.held_resources = list(self.held)
        m.waiting_for = self.waiting_for
        m.healthy = self.healthy
        m.path_xy = [float(v) for v in self.path_xy] if self.nav_status == "NAVIGATING" else []
        self.status_pub.publish(m)

    # ================================================================== resource helpers
    def call(self, client, request, timeout: float = 5.0):
        if not client.wait_for_service(timeout_sec=3.0):
            return None
        fut = client.call_async(request)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def request_resources(self, resources: List[str], priority: float, try_only: bool = False) -> Tuple[str, int]:
        r = RequestResources.Request()
        r.robot_id, r.resources, r.priority = self.robot, resources, float(priority)
        r.order_id = self.order.order_id if self.order else ""
        r.try_only = try_only
        res = self.call(self.req_cli, r)
        if res is None:
            return "ERROR", 0
        return res.status, int(res.queue_position)

    def try_reserve(self, resources: List[str], priority: float) -> bool:
        """Reserve everything right now or nothing; never joins the queue."""
        status, _ = self.request_resources(resources, priority, try_only=True)
        if status != "GRANTED":
            return False
        with self.lock:
            self.held = sorted(set(self.held) | set(resources))
            self.waiting_for = ""
        return True

    def release_resources(self, resources: Optional[List[str]]) -> None:
        r = ReleaseResources.Request()
        r.robot_id, r.resources = self.robot, resources or []
        self.call(self.rel_cli, r)
        with self.lock:
            if not resources:
                self.held = []
            else:
                self.held = [h for h in self.held if h not in resources]

    def acquire(self, resources: List[str], priority: float, waiting_state: Optional[str], what: str,
                alternative=None) -> List[str]:
        """Block until all resources are granted.  Waits in ``waiting_state`` (None = keep the current state)."""
        t_start = self.now()
        waiting = False
        while True:
            if self.reset_flag:
                raise OrderAbort("reset")
            status, pos = self.request_resources(resources, priority)
            if status == "GRANTED":
                with self.lock:
                    self.held = sorted(set(self.held) | set(resources))
                    self.waiting_for = ""
                if waiting:
                    self.event("reservation", "info", f"{self.robot} granted {','.join(resources)} after "
                               f"{self.now() - t_start:.0f}s wait", self.now() - t_start)
                return resources
            if status == "DENIED":
                raise TaskFailed("reservation", f"reservation denied for {resources}")
            if not waiting:
                waiting = True
                if waiting_state is not None:
                    self.set_state(waiting_state)
                self.nav_status = "WAITING"
            self.waiting_for = f"{what} {','.join(resources)} (#{pos})"
            if alternative is not None:
                alt = alternative(self.now() - t_start)
                if alt:
                    return alt
            if self.estop:
                pass
            self.sleep(1.0)

    # ================================================================== navigation
    def navigate(self, x: float, y: float, yaw: float, label: str, interruptible=None) -> str:
        """Send a Nav2 goal and block.  Returns SUCCEEDED | FAILED | STALLED | TIMEOUT | CANCELED."""
        self.goal, self.destination = (x, y, yaw), label
        if not self.nav_cli.wait_for_server(timeout_sec=20.0):
            return "FAILED"
        t_start = self.now()
        best_remaining, t_progress = float("inf"), self.now()
        hold_used = 0.0                                      # s spent waiting for obstacles on this trip
        while True:
            if self.reset_flag:
                raise OrderAbort("reset")
            while self.estop:                                # hold during emergency stop
                self.nav_status = "HELD"
                self.sleep(0.5)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.behavior_tree = self.bt_xml
            fut = self.nav_cli.send_goal_async(goal)
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 10:
                time.sleep(0.02)
            gh = fut.result() if fut.done() else None
            if gh is None or not gh.accepted:
                self.nav_status = "FAILED"
                return "FAILED"
            self.current_nav_handle = gh
            self.nav_status = "NAVIGATING"
            res_fut = gh.get_result_async()
            interrupted = False
            last_tick = self.now()
            while not res_fut.done():
                time.sleep(0.1)
                tick = self.now()
                if self.yielding():                          # waiting for an obstacle is not a lack of progress
                    t_start, t_progress = t_start + tick - last_tick, t_progress + tick - last_tick
                last_tick = tick
                if self.yielding() and self.safety.zone == "STOP" and hold_used < MAX_HOLD_PER_TRIP:
                    # stopped by the safety gate: pause the Nav2 goal so its progress checker does not abort it
                    gh.cancel_goal_async()
                    hold_used += self.hold_until_clear(label, MAX_HOLD_PER_TRIP - hold_used)
                    t_start, t_progress = self.now(), self.now()
                    interrupted = True
                    break
                if self.replan_due():
                    self.note_replan(label)
                    gh.cancel_goal_async()
                    self.clear_costmaps()
                    interrupted = True
                    break
                if self.reset_flag:
                    gh.cancel_goal_async()
                    raise OrderAbort("reset")
                if self.estop:
                    gh.cancel_goal_async()
                    interrupted = True
                    break
                if interruptible and interruptible():
                    gh.cancel_goal_async()
                    self.current_nav_handle = None
                    self.nav_status = "IDLE"
                    return "CANCELED"
                if self.pose is not None:
                    remaining = math.dist(self.pose[:2], (x, y))
                    if remaining < best_remaining - 0.15:
                        best_remaining, t_progress = remaining, self.now()
                    if self.now() - t_progress > self.stall_timeout and self.speed < 0.05:
                        gh.cancel_goal_async()
                        self.nav_status = "STALLED"
                        self.current_nav_handle = None
                        return "STALLED"
                if self.now() - t_start > self.nav_timeout:
                    gh.cancel_goal_async()
                    self.nav_status = "TIMEOUT"
                    self.current_nav_handle = None
                    return "TIMEOUT"
            self.current_nav_handle = None
            if interrupted:
                continue                                      # re-send the goal (e-stop released, replan or hold)
            status = res_fut.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.nav_status = "SUCCEEDED"
                return "SUCCEEDED"
            if status != GoalStatus.STATUS_CANCELED and self.must_hold() and hold_used < MAX_HOLD_PER_TRIP:
                # Nav2 gave up while a worker / forklift fills the corridor: wait for it to move on, then retry.
                # This is not a navigation failure and does not use up one of the agent's recovery attempts.
                hold_used += self.hold_until_clear(label, MAX_HOLD_PER_TRIP - hold_used)
                t_start, t_progress = self.now(), self.now()
                continue
            self.nav_status = "FAILED"
            return "FAILED" if status != GoalStatus.STATUS_CANCELED else "CANCELED"

    def hold_until_clear(self, label: str, budget: float) -> float:
        """Stand still until the obstacle has gone (plus a short settle), at most ``budget`` s. Returns the time."""
        t0 = self.now()
        self.nav_status = "HOLDING"
        what = (self.safety.nearest_type if self.safety_fresh() else "") or "obstacle"
        self.event("obstacle_hold", "info", f"{self.robot} holding on the way to {label}: waiting for {what} to pass")
        clear_since = None
        while self.now() - t0 < budget:
            if self.reset_flag:
                raise OrderAbort("reset")
            if self.must_hold():
                clear_since = None
            elif clear_since is None:
                clear_since = self.now()
            elif self.now() - clear_since >= HOLD_CLEAR_SETTLE:
                break
            self.sleep(0.25)
        self.clear_costmaps()                                 # forget the obstacle's old costmap footprint
        return self.now() - t0

    def clear_costmaps(self) -> None:
        for cli in (self.clear_local, self.clear_global):
            self.call(cli, ClearEntireCostmap.Request(), timeout=3.0)

    def navigate_with_recovery(self, x: float, y: float, yaw: float, label: str, resume_state: str,
                               pos_tol: float = 0.55, interruptible=None) -> None:
        """Drive to a pose, running the agent level recovery ladder if Nav2 gives up."""
        last = "FAILED"
        for attempt in range(1, self.nav_attempts + 1):
            if self.revoked is not None and resume_state in (NAV_SHELF, POSITIONING):
                raise TaskFailed("revoked", "aisle reservation revoked while navigating")
            result = self.navigate(x, y, yaw, label, interruptible)
            if result == "CANCELED" and interruptible:
                return
            if result == "SUCCEEDED" and (self.pose is None or math.dist(self.pose[:2], (x, y)) < pos_tol):
                return
            last = result if result != "SUCCEEDED" else "OFF_TARGET"
            self.event("nav_failure", "warn", f"{label}: navigation {last} (attempt {attempt}/{self.nav_attempts})",
                       attempt)
            self.set_state(RECOVERING)
            self.nav_status = "RECOVERING"
            self.get_logger().warn(f"[{self.robot}] navigation to {label} {last}: recovery {attempt}")
            self.event("recovery", "warn", f"{self.robot} navigation recovery #{attempt} ({last})", attempt)
            self.clear_costmaps()
            self.sleep(2.0 + 3.0 * attempt)                    # give a blocking robot time to move on
            self.set_state(resume_state)
        raise TaskFailed("navigation", f"navigation to {label} failed ({last})")

    # ================================================================== corridor routes
    def drive_route(self, x: float, y: float, yaw: float, label: str, resume_state: str,
                    pos_tol: float = 0.55) -> None:
        """Drive pocket to pocket along the corridor lane.  The caller already owns the cells of the route."""
        self.transit_target_x = RT.column_x(x, y)
        self.transit_entered = False
        route = RT.waypoints(self.pose[:2], (x, y, yaw))
        for wx, wy, wyaw in route[:-1]:
            near = lambda wp=(wx, wy): self.pose is not None and math.dist(self.pose[:2], wp) < WAYPOINT_RADIUS  # noqa: E731
            for _ in range(WAYPOINT_TRIES):
                self.navigate_with_recovery(wx, wy, wyaw, label, resume_state, interruptible=near)
                if near():
                    break
            else:
                raise TaskFailed("navigation", f"corridor waypoint ({wx:.2f},{wy:.2f}) of {label} not reached")
        self.navigate_with_recovery(x, y, yaw, label, resume_state, pos_tol=pos_tol)
        self.finish_transit()

    def finish_transit(self) -> None:
        self.transit_target_x = None
        self.transit_entered = False
        cells = [h for h in self.held if h in L.CROSS_CELLS]
        if cells:
            self.release_resources(cells)

    def reserve_evacuation(self, cells: List[str], priority: float) -> None:
        """Get the corridor cells needed to leave this spot.  A robot that was interrupted inside the corridor already
        owns cells and may not queue for more, so it keeps asking without joining the queue."""
        if not any(h in L.CROSS_CELLS for h in self.held):
            if cells:
                self.acquire(cells, priority, None, "corridor")
            return
        while not self.try_reserve(cells, priority):
            self.waiting_for = f"corridor {','.join(cells)}"
            self.sleep(1.0)

    def retreat_to_bay(self, resume_state: str) -> None:
        """Leave the current pocket for the robot's private bay, which nobody else can occupy."""
        bx, by, byaw = L.bay_pose(self.robot)
        self.exiting = True
        self.reserve_evacuation(RT.route_cells(self.pose[:2], (bx, by)), self.order.deadline if self.order else 1e9)
        self.drive_route(bx, by, byaw, "bay", resume_state, pos_tol=0.45)
        zones_left = [h for h in self.held if h in L.ZONES and self.zone_cleared(h)]
        if zones_left:
            self.release_resources(zones_left)
        self.exiting = False

    # ================================================================== fine alignment (reference pose, see __init__)
    def fine_align(self, px: float, py: float, pyaw: float, pos_tol: float = 0.015, yaw_tol: float = 0.025,
                   timeout: float = 45.0, max_reverse: float = 0.30) -> bool:
        """Creep the base onto the pick/drop pose (Nav2's goal tolerance is 10 cm / 6 deg): heading first, then
        straight forward / back for depth; a few cm sideways are left to the arm's turret (warehouse_common.align,
        written for the skid-steer base). ``pos_tol`` / ``yaw_tol`` tighten the depth / heading tolerances."""
        cfg = AL.AlignConfig(depth_tol=max(pos_tol, 0.012), yaw_tol=max(yaw_tol, 0.03), max_reverse=max_reverse)
        t_start = self.now()
        ok = False
        stable = 0
        while self.now() - t_start < timeout:
            if self.reset_flag:
                raise OrderAbort("reset")
            pose = self.reference_pose or self.pose
            if self.estop or pose is None:
                self.sleep(0.2)
                continue
            c = AL.command(pose, (px, py, pyaw), cfg)
            cmd = Twist()
            if c.done:
                stable += 1
                if stable >= 3:
                    ok = True
                    break
            else:
                stable = 0
                cmd.linear.x, cmd.angular.z = c.v, c.w
            self.align_pub.publish(cmd)
            time.sleep(0.1)
        self.align_pub.publish(Twist())
        self.sleep(0.3)
        pose = self.reference_pose or self.pose
        if pose:
            self.get_logger().info(f"[{self.robot}] fine alignment {'ok' if ok else 'TIMEOUT'}: error "
                                   f"{math.dist(pose[:2], (px, py)):.3f} m, "
                                   f"{abs(L.wrap_angle(pose[2] - pyaw)):.3f} rad")
        return ok

    # ================================================================== manipulation
    def run_pick_place(self, mode: str, item_id: str, station_id: str = "") -> Tuple[bool, str]:
        if not self.pp_cli.wait_for_server(timeout_sec=20.0):
            return False, "pick_place server unavailable"
        goal = PickPlace.Goal()
        goal.mode, goal.item_id, goal.station_id = mode, item_id, station_id
        fut = self.pp_cli.send_goal_async(goal)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 10:
            time.sleep(0.02)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            return False, "manipulation goal rejected"
        self.current_pp_handle = gh
        res_fut = gh.get_result_async()
        while not res_fut.done():
            time.sleep(0.1)
            if self.reset_flag:
                gh.cancel_goal_async()
                raise OrderAbort("reset")
        self.current_pp_handle = None
        r = res_fut.result().result
        return bool(r.success), r.message

    def zone_cleared(self, zid: str, margin: float = 0.42) -> bool:
        """Has the robot completely LEFT this zone?  Every exit leads south, so a zone is cleared once the robot is
        south of its southern boundary (plus a margin for the robot body).  Zones the robot has not reached yet
        (further inside the aisle, i.e. north of the robot) are NOT cleared - they must stay reserved because the
        robot still has to drive through them on its way out."""
        z = L.ZONES[zid]
        return self.pose is not None and self.pose[1] < z.y0 - margin

    def zones_occupied(self, margin: float = 0.42) -> List[str]:
        """Held zones the robot is still in, or still has to pass through."""
        return [h for h in self.held if h in L.ZONES and not self.zone_cleared(h, margin)]

    def release_clear_zones(self) -> None:
        """Release reservations the robot has physically left (never the ones it is still inside)."""
        rel = [h for h in self.held if h in L.ZONES and self.zone_cleared(h)]
        if self.station_to_release is None:
            rel += [h for h in self.held if h in L.STATIONS]
        if rel:
            self.release_resources(rel)

    # ================================================================== resource monitor (progressive release)
    def monitor_resources(self) -> None:
        if self.pose is None:
            return
        px, py = self.pose[0], self.pose[1]
        # aisle zones: release the ones the robot has completely left (passed to the south) while exiting
        if self.exiting and self.held:
            rel = [rid for rid in list(self.held) if rid in L.ZONES and self.zone_cleared(rid)]
            if rel:
                threading.Thread(target=self.release_resources, args=(rel,), daemon=True).start()
        # corridor cells: release the ones behind the robot, and all of them once it is inside the destination pocket
        if self.transit_target_x is not None:
            self.transit_entered = self.transit_entered or not RT.clear_of_corridor(py)
            cells = [h for h in self.held if h in L.CROSS_CELLS]
            if self.transit_entered and cells:
                arrived = RT.clear_of_corridor(py)
                keep = [] if arrived else RT.cells_for_span(px, self.transit_target_x)
                rel = [c for c in cells if c not in keep]
                if rel:
                    threading.Thread(target=self.release_resources, args=(rel,), daemon=True).start()
        # packing station: release once the robot drove away from the drop pose
        if self.station_to_release is not None:
            sid, xy = self.station_to_release
            if math.dist((px, py), xy) > 0.95:
                self.station_to_release = None
                threading.Thread(target=self.release_resources, args=([sid],), daemon=True).start()

    # ================================================================== main loop
    def work_loop(self) -> None:
        while rclpy.ok():
            try:
                time.sleep(0.2)
                if self.state == FAULTED:
                    self.fault_recovery()
                    continue
                if self.reset_flag or self.pose is None:
                    continue
                if self.charge_needed():
                    self.charge_cycle()
                    continue
                with self.lock:
                    nxt = self.queue.pop(0) if self.queue else None
                if nxt is None:
                    continue
                self.run_order(nxt)
            except OrderAbort:
                self.get_logger().warn(f"[{self.robot}] order aborted")
            except Exception as e:                           # noqa: BLE001
                self.get_logger().error(f"[{self.robot}] unexpected error: {e!r}")
                self.fail_hard(f"exception {e!r}")

    def fault_recovery(self) -> None:
        """Cool-down, then drive back to the bay (leaving any aisle the robot is stuck in) and return to service."""
        self.nav_status = "FAULT"
        t = self.now()
        while self.now() - t < self.fault_cooldown and not self.reset_flag:
            time.sleep(0.5)
        if self.reset_flag:
            return
        self.get_logger().info(f"[{self.robot}] fault cool-down over, driving back to the bay")
        try:
            # healthy again before moving: the traffic manager frees the reservations of a faulted robot
            self.healthy = True
            self.set_state_force(RECOVERING)
            self.clear_costmaps()
            self.retreat_to_bay(RECOVERING)
            self.release_clear_zones()
            if not self.zones_occupied():
                self.release_resources(None)
            self.exiting = False
            self.state = IDLE
            self.healthy = True
            self.nav_status = "IDLE"
            self.event("recovery", "info", f"{self.robot} returned from FAULTED to IDLE")
        except OrderAbort:
            return
        except Exception as e:                              # noqa: BLE001
            self.get_logger().error(f"fault recovery failed: {e!r}")
            self.healthy = False
            self.state = FAULTED

    def fail_hard(self, why: str) -> None:
        o = self.order
        if o is not None:
            self.update_order("PENDING", f"robot_failed:{why}")
        self.release_resources(None)
        self.order = None
        self.exiting = False
        self.healthy = False
        self.tasks_failed += 1
        self.state = FAULTED
        self.event("recovery", "error", f"{self.robot} FAULTED: {why}")

    # ------------------------------------------------------------------ one order
    def run_order(self, order: Order) -> None:
        self.order = order
        self.revoked = None
        self.exiting = False
        self.cur_station = order.station_id
        self.begin_order_energy()
        self.set_state(ASSIGNED)
        self.update_order("IN_PROGRESS")
        self.event("order_started", "info", f"{self.robot} started {order.order_id}: {order.item_name} from shelf "
                   f"{order.shelf_id} to {order.station_id}")
        held_item = False
        try:
            self.battery_checkpoint(order)
            zones = L.zones_for_item(order.item_id)
            self.pick_phase(order, zones)
            held_item = True
            self.order_picked = True
            self.battery_checkpoint(order)
            self.deliver_phase(order)
            # ---- delivered & verified
            self.set_state(COMPLETED)
            self.tasks_completed += 1
            self.update_order("COMPLETED")
            self.note_battery_safe_delivery(order)
            self.restock_pub.publish(String(data=order.item_id))
            self.event("order_completed", "info", f"{self.robot} delivered {order.order_id}")
            self.order = None
            self.go_home_or_next()
        except BatteryInterrupt as e:
            self.interrupt_order(order, e.reason)
        except OrderAbort:
            self.order = None
            self.release_resources(None)
            self.set_state_force(IDLE)
            raise
        except TaskFailed as e:
            self.handle_failure(order, e, held_item)

    def set_state_force(self, s: str) -> None:
        with self.lock:
            self.state = s

    def pick_phase(self, order: Order, zones: List[str]) -> None:
        priority = order.deadline
        px, py, pyaw = L.item_pick_pose(order.item_id)
        # 1. aisle + corridor route, reserved together (waits in the bay, or was reserved while leaving a station)
        self.set_state(WAIT_AISLE)
        if self.prereserved_for != order.order_id:
            route = RT.route_cells(self.pose[:2], (px, py))
            self.acquire(zones + route, priority, WAIT_AISLE, "aisle", alternative=self.aisle_alternative(order))
        self.prereserved_for = ""
        self.battery_checkpoint(order)                     # the wait for the aisle may have cost a lot of energy
        # 2. navigate to the shelf
        self.set_state(NAV_SHELF)
        self.drive_route(px, py, pyaw, f"shelf {order.shelf_id} ({order.item_name})", NAV_SHELF)
        # 3. align + settle (closed loop on the simulator pose)
        self.set_state(POSITIONING)
        self.fine_align(px, py, pyaw)
        t0 = self.now()
        while self.speed > 0.03 and self.now() - t0 < 6.0:
            self.sleep(0.3)
        self.sleep(0.5)
        # 4. pick
        self.set_state(PICKING)
        self.nav_status = "IDLE"
        self.goal = None
        for realign in range(3):
            ok, msg = self.run_pick_place("pick", order.item_id)
            if ok or not msg.startswith("MISALIGNED"):
                break
            self.get_logger().warn(f"[{self.robot}] {msg} -> re-aligning (try {realign + 1})")
            self.fine_align(px, py, pyaw, pos_tol=0.02)
            self.sleep(0.5)
        if not ok:
            self.event("pickup_failure", "warn", f"pick failed: {msg}")
            raise TaskFailed("pickup", msg)
        # the arm reaction can creep the base towards the shelf: restore the stand-off before Nav2 takes over
        self.fine_align(px, py, pyaw, pos_tol=0.04, yaw_tol=0.06, timeout=25.0)

    def aisle_alternative(self, order: Order):
        """After a long wait try another queued order whose resources are free (avoid idling and blocking)."""
        def alt(waited: float):
            if waited < self.aisle_swap_after:
                return None
            with self.lock:
                others = [q for q in self.queue if q.order_id != order.order_id]
            if not others or self.traffic is None:
                return None
            free = {z.zone_id for z in self.traffic.zones if z.owner == "" and not z.queue}
            for q in others:
                if set(L.zones_for_item(q.item_id)) <= free:
                    with self.lock:
                        self.queue.remove(q)
                        self.queue.insert(0, q)          # the free order runs next ...
                        self.queue.insert(1, order)      # ... and this one waits behind it
                    self.release_resources(None)
                    self.event("recovery", "warn", f"{self.robot} waited {waited:.0f}s for aisle; swapped "
                               f"{order.order_id} with {q.order_id}", waited)
                    raise TaskFailed("swap", f"swapped with {q.order_id}")
            return None
        return alt

    def deliver_phase(self, order: Order) -> None:
        self.exiting = True
        station = order.station_id
        self.set_state(NAV_PACK)
        priority = order.deadline
        dx, dy, dyaw = L.station_drop_pose(station)
        direct_station = self.reserve_direct_route(station, priority)
        if direct_station:
            station = direct_station
            dx, dy, dyaw = L.station_drop_pose(station)
            self.drive_route(dx, dy, dyaw, f"packing station {station}", NAV_PACK)
            zones_left = [h for h in self.held if h in L.ZONES]
            if zones_left:
                self.release_resources(zones_left)
            self.exiting = False
        else:
            # the station or the corridor is busy: free the aisle for others and wait in the private bay.  A robot
            # never queues for a station while it owns an aisle - that would be hold-and-wait
            self.retreat_to_bay(NAV_PACK)
            route = RT.route_cells(self.pose[:2], (dx, dy))
            self.set_state(WAIT_PACK)
            self.acquire([station] + route, priority, WAIT_PACK, "station",
                         alternative=self.station_alternative(order))
            station = self.cur_station
            dx, dy, dyaw = L.station_drop_pose(station)
            self.set_state(NAV_PACK)
            self.drive_route(dx, dy, dyaw, f"packing station {station}", NAV_PACK)
        self.waiting_for = ""
        self.cur_station = station
        self.align_at_station(station, dx, dy, dyaw)
        t0 = self.now()
        while self.speed > 0.03 and self.now() - t0 < 6.0:
            self.sleep(0.3)
        self.set_state(DROPPING)
        self.nav_status = "IDLE"
        self.goal = None
        ok, msg = self.run_pick_place("place", order.item_id, station)
        self.station_to_release = (station, (dx, dy))
        if ok:
            self.fine_align(dx, dy, dyaw, pos_tol=0.04, yaw_tol=0.06, timeout=25.0)
        if not ok:
            self.event("delivery_failure", "warn", f"drop failed: {msg}")
            raise TaskFailed("delivery", msg)

    def reserve_direct_route(self, preferred: str, priority: float) -> str:
        """Try for a little while to get a station and the corridor to it in one step.  Returns the station or ""."""
        options = RT.stations_by_distance(self.pose[:2]) if self.flexible_station else [preferred]
        t_start = self.now()
        while True:
            for station in options:
                dx, dy, _ = L.station_drop_pose(station)
                if self.try_reserve([station] + RT.route_cells(self.pose[:2], (dx, dy)), priority):
                    self.waiting_for = ""
                    if station != preferred:
                        self.event("station_reassigned", "info",
                                   f"{self.robot} delivers to the nearest free station {station} instead of {preferred}")
                    return station
            if self.now() - t_start >= self.direct_route_wait:
                return ""
            self.waiting_for = "route to a packing station"
            self.sleep(1.0)

    def station_alternative(self, order: Order):
        def alt(waited: float):
            if waited < self.station_switch_after or self.traffic is None:
                return None
            for st in self.traffic.stations:
                if st.owner == "" and not st.queue and st.zone_id != self.cur_station:
                    dx, dy, _ = L.station_drop_pose(st.zone_id)
                    resources = [st.zone_id] + RT.route_cells(self.pose[:2], (dx, dy))
                    if self.try_reserve(resources, order.deadline):
                        self.event("recovery", "warn", f"{self.robot} waited {waited:.0f}s for {self.cur_station}; "
                                   f"switching to free station {st.zone_id}", waited)
                        self.cur_station = st.zone_id
                        return resources
            return None
        return alt

    def reserve_next_order_route(self) -> bool:
        """Standing at a station with another order queued: go straight to its shelf if the way is free."""
        with self.lock:
            nxt = self.queue[0] if self.queue else None
        if nxt is None:
            return False
        px, py, _ = L.item_pick_pose(nxt.item_id)
        resources = L.zones_for_item(nxt.item_id) + RT.route_cells(self.pose[:2], (px, py))
        if not self.try_reserve(resources, nxt.deadline):
            return False
        self.prereserved_for = nxt.order_id
        return True

    def go_home_or_next(self) -> None:
        """After a delivery: head for the next shelf when its route is free, otherwise clear the station for the bay."""
        self.set_state_force(COMPLETED)
        if self.charge_needed() or not self.reserve_next_order_route():
            try:
                self.retreat_to_bay(COMPLETED)
            except TaskFailed:
                self.get_logger().warn(f"[{self.robot}] could not return to bay")
        self.set_state_force(IDLE)
        self.nav_status = "IDLE"
        self.goal, self.destination = None, ""

    # ------------------------------------------------------------------ failure handling
    def handle_failure(self, order: Order, e: TaskFailed, held_item: bool) -> None:
        self.get_logger().error(f"[{self.robot}] order {order.order_id} failed: {e.kind}: {e.detail}")
        if e.kind == "swap":
            # the swapped-in order is already first in the queue (acquire released the reservation)
            self.order = None
            self.set_state_force(IDLE)
            return
        self.tasks_failed += 1
        if e.kind == "navigation":
            self.event("nav_failure", "error", f"{self.robot} gave up on {order.order_id}: {e.detail}")
        self.set_state_force(RECOVERING)
        self.nav_status = "RECOVERING"
        self.exiting = True
        # leave the aisle / station area so nobody is blocked; reservations are only released once the robot
        # has PHYSICALLY left the zone (a robot that is stuck inside keeps the aisle reserved)
        cleared = False
        self.prereserved_for = ""
        try:
            for _ in range(3):
                try:
                    self.retreat_to_bay(RECOVERING)
                except TaskFailed as nav_error:
                    self.get_logger().warn(f"[{self.robot}] retreat after failure: {nav_error.detail}")
                self.release_clear_zones()
                if not self.zones_occupied():
                    cleared = True
                    break
                self.clear_costmaps()
                self.sleep(3.0)
        except OrderAbort:
            raise
        except Exception as retreat_error:                   # noqa: BLE001
            self.get_logger().error(f"[{self.robot}] retreat after failure aborted: {retreat_error!r}")
        if cleared:
            self.release_resources(None)
        self.exiting = False
        self.restock_pub.publish(String(data=order.item_id))      # put a dropped / displaced item back on its shelf
        reason = f"robot_failed:{self.robot}:{e.kind}:{e.detail}"
        # the item was put back on its shelf above, so a lost / dropped item is retried like any other failure
        if order.attempts + 1 >= int(self.get_parameter("max_order_attempts").value):
            self.update_order("FAILED", reason)
            self.event("order_failed", "error", f"{order.order_id} failed after retries: {e.detail}",
                       order_id=order.order_id)
        else:
            self.update_order("PENDING", reason)
        self.order = None
        self.set_state_force(IDLE)
        self.nav_status = "IDLE"
        if e.kind == "navigation" or not cleared:
            # a robot that repeatedly cannot navigate is taken out of service for a while
            self.healthy = False
            self.set_state_force(FAULTED)

    def arm_to_safe(self) -> None:
        pass                                                  # the arm node always stows itself after an action


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotAgent()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
