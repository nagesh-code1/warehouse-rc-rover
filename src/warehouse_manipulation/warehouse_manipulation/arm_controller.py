#!/usr/bin/env python3
"""Arm controller / pick-and-place action server (one instance per robot, in the robot namespace).

The arm sits on a mast above the 4WD RC rover; a cargo basket rides on the rear deck.

Action  ``pick_place`` (warehouse_robot_interfaces/PickPlace)
  pick : stow -> raised "safe" pose -> pre-grasp -> straight-line approach -> close gripper -> verify grasp
         (finger gap) -> lift -> straight-line retract -> tuck -> turret swing to the basket -> lower the item into
         the basket pocket -> open the gripper -> back out -> stow -> verify with the basket LOAD SENSOR (contact
         sensor on the basket floor) that the item is in the basket.   Up to ``max_attempts`` grasp tries.
  place: load sensor check -> turret swing to the basket -> open hand down over the item -> close -> lift (load
         sensor must go empty) -> swing to the front -> safe pose -> pre-place -> approach -> open gripper ->
         retract -> stow -> verify (item resting on the packing table, basket empty, gripper open)

The robot drives with an EMPTY hand: the item rides loose in the basket. Grasping is real contact physics in
Gazebo: two friction fingers close on the 6 cm item, nothing is attached or teleported. Inverse kinematics is
analytic (warehouse_common.kinematics).

The node publishes ``manipulating`` (Bool) while the arm is working; the cmd_vel gate uses it to keep the
mobile base locked.  The item to pick is located by the robot's Raspberry Pi Camera 3: AprilTag detections
(tag_detector -> tag_detections, base_link) are fused over ~1 s while the arm is stowed, and the arm grasps there; no
stable detection = ITEM_NOT_SEEN. (Parameter use_vision:=false falls back to the simulator's item pose.) The simulator
pose is still read to LOG the camera error and for the referee checks; the basket side uses only the robot's own
geometry and its load sensor. Navigation uses AMCL.
"""
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Bool, Float64, String

from warehouse_common import kinematics as K
from warehouse_common import layout as L
from warehouse_common import vision as V
from warehouse_robot_interfaces.action import PickPlace
from warehouse_robot_interfaces.msg import EntityPoses, WarehouseEvent

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
GRIP_OPEN = 0.065
GRIP_CLOSED = 0.0
ITEM_WIDTH = L.ITEM_W
NOMINAL_REACH = 0.51          # item distance in front of base_link at the pick pose
REACH_TOLERANCE = 0.04
# the hand approaches along the turret direction (radially), so a sideways offset only turns the turret; the base's
# fine alignment leaves up to 5 cm sideways to the arm (warehouse_common.align)
LATERAL_TOLERANCE = 0.07
GUARD_STEP = 0.005           # m per step of the guarded descent into the basket
BASKET_GRASP_BIAS = 0.006    # grasp 6 mm deeper than the sensed item centre: keeps the palm clear of the item
PLACE_HOVER = 0.05           # item carried this far above its final height while moving over the table
PLACE_OVERTRAVEL = 0.03      # the guarded place goes at most this far below the nominal place height
PLACE_DROP = 0.006           # the item is let go this far above the table top
PLACE_STEP = 0.003           # m per step of the guarded place
CONTACT_LAG = 0.004          # hand this far above its command = the item is resting on something
GRIP_SLIP = 0.003            # finger gap change that means the item is being pushed in the grip
BASKET_OVERTRAVEL = 0.01     # the guarded descent goes at most this far below the nominal basket point


class Abort(Exception):
    pass


def radial(p) -> Tuple[float, float]:
    """Unit vector from the turret axis towards point p (base frame): the direction the hand points at p."""
    dx, dy = p[0] - K.BASE_TO_SHOULDER[0], p[1] - K.BASE_TO_SHOULDER[1]
    d = math.hypot(dx, dy) or 1.0
    return dx / d, dy / d


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ArmController(Node):
    def __init__(self) -> None:
        super().__init__("arm_controller")
        self.robot = self.get_namespace().strip("/") or "robot1"
        self.declare_parameter("max_attempts", 3)
        self.declare_parameter("speed_scale", 1.0)       # >1 = slower
        self.declare_parameter("use_vision", True)       # pick from the Pi camera's AprilTag detections
        self.max_attempts = int(self.get_parameter("max_attempts").value)
        self.speed = float(self.get_parameter("speed_scale").value)
        self.use_vision = bool(self.get_parameter("use_vision").value)
        self.tag_samples: Dict[str, List[Tuple[float, Tuple[float, float, float]]]] = {}
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.joint_pos: Dict[str, float] = {}
        self.gt: Dict[str, Tuple[float, float, float, float]] = {}      # name -> x y z yaw
        self.estop = False
        self.reset_requested = False
        self.busy = False
        self.cmd_q: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0)
        self.grip_cmd = GRIP_OPEN
        self.holding_item = ""
        self.in_basket = False            # the carried item lies in the rear basket (not in the hand)
        self.item_below_hand = 0.0        # item centre below the grasp point, measured when re-grasped in the basket
        self.basket_seen: Dict[str, float] = {}     # item model -> last sim time the load sensor felt it
        self.basket_touch: Dict[str, Tuple[float, float]] = {}   # item model -> mean contact point (world x, y)
        self.status = "UNKNOWN"
        self.initialised = False

        self.jpubs = [self.create_publisher(Float64, f"arm/joint{i}/cmd_pos", 10) for i in range(1, 5)]
        self.gl_pub = self.create_publisher(Float64, "gripper/left/cmd_pos", 10)
        self.gr_pub = self.create_publisher(Float64, "gripper/right/cmd_pos", 10)
        self.manip_pub = self.create_publisher(Bool, "manipulating", LATCHED)
        self.status_pub = self.create_publisher(String, "arm_status", LATCHED)
        self.grip_status_pub = self.create_publisher(String, "gripper_status", LATCHED)
        self.event_pub = self.create_publisher(WarehouseEvent, "/warehouse/events", 20)

        self.create_subscription(JointState, "joint_states", self.on_joints, 10, callback_group=self.cb)
        self.create_subscription(EntityPoses, "/warehouse/ground_truth", self.on_gt, 10, callback_group=self.cb)
        self.create_subscription(Bool, "/warehouse/estop", self.on_estop, LATCHED, callback_group=self.cb)
        self.create_subscription(String, "/warehouse/reset", self.on_reset, 10, callback_group=self.cb)
        self.create_subscription(Contacts, "basket_contact", self.on_basket, 10, callback_group=self.cb)
        self.create_subscription(EntityPoses, "tag_detections", self.on_tags, 10, callback_group=self.cb)

        self.server = ActionServer(self, PickPlace, "pick_place", execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                   callback_group=self.cb)
        self.create_timer(0.5, self.housekeeping, callback_group=self.cb)
        self.manip_pub.publish(Bool(data=False))
        self.get_logger().info(f"arm_controller for {self.robot} ready")

    # ------------------------------------------------------------------ subscriptions
    def on_joints(self, msg: JointState) -> None:
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                self.joint_pos[n] = p

    def on_gt(self, msg: EntityPoses) -> None:
        with self.lock:
            for n, p in zip(msg.names, msg.poses):
                self.gt[n] = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def on_estop(self, msg: Bool) -> None:
        self.estop = msg.data

    def on_reset(self, msg: String) -> None:
        if msg.data == "begin":
            self.reset_requested = True
            self.holding_item = ""
            self.in_basket = False
            with self.lock:
                self.basket_seen.clear()
            if not self.busy:
                threading.Thread(target=self.stow_now, daemon=True).start()
        elif msg.data == "done":
            self.reset_requested = False

    def on_goal(self, goal) -> GoalResponse:
        if self.busy or self.estop:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ helpers
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep_sim(self, secs: float) -> None:
        """Sleep in simulation time (freezes while estopped or the simulation is paused)."""
        end = self.now() + secs / max(1e-3, 1.0)
        last = self.now()
        while True:
            time.sleep(0.02)
            t = self.now()
            if self.estop:
                end += t - last                     # do not count estop time
            last = t
            if t >= end:
                return
            if self.reset_requested and self.busy:
                raise Abort("reset")

    def set_status(self, s: str) -> None:
        if s != self.status:
            self.status = s
            self.status_pub.publish(String(data=s))

    def gripper_width(self) -> float:
        with self.lock:
            return self.joint_pos.get("finger_left_joint", 0.0) + self.joint_pos.get("finger_right_joint", 0.0)

    def publish_grip_status(self) -> None:
        w = self.gripper_width()
        if w > 0.10:
            s = "OPEN"
        elif ITEM_WIDTH - 0.02 <= w <= ITEM_WIDTH + 0.02:
            s = "HOLDING"
        elif w < 0.02:
            s = "EMPTY_CLOSED"
        else:
            s = "MOVING"
        if self.in_basket and s != "HOLDING":
            s = "BASKET"                      # hand empty, the carried item rides in the basket
        self.grip_status_pub.publish(String(data=s))

    def housekeeping(self) -> None:
        self.publish_grip_status()
        if not self.initialised and len(self.joint_pos) >= 6 and self.now() > 1.0:
            self.initialised = True
            threading.Thread(target=self.stow_now, daemon=True).start()
        # keep the commands alive (position controllers hold the last command, this is a safety refresh)
        if self.initialised and not self.busy:
            self.send_q(self.cmd_q)
            self.send_grip(self.grip_cmd)

    def current_q(self) -> Tuple[float, ...]:
        with self.lock:
            return tuple(self.joint_pos.get(f"arm_joint{i}", 0.0) for i in range(1, 5))

    def send_q(self, q) -> None:
        self.cmd_q = tuple(q)
        for pub, v in zip(self.jpubs, q):
            pub.publish(Float64(data=float(v)))

    def send_grip(self, v: float) -> None:
        self.grip_cmd = v
        self.gl_pub.publish(Float64(data=float(v)))
        self.gr_pub.publish(Float64(data=float(v)))

    def move_joints(self, q_to, duration: float) -> None:
        q_from = self.cmd_q if self.initialised else self.current_q()
        duration *= self.speed
        t0, elapsed, last = self.now(), 0.0, self.now()
        while elapsed < duration:
            time.sleep(0.04)
            t = self.now()
            if not self.estop:
                # time dilation: if this thread was starved of CPU (heavily loaded machine) the trajectory must NOT
                # jump ahead - a jump would make the arm sweep through the item - it just continues more slowly
                elapsed += min(t - last, 0.06)
            last = t
            f = min(1.0, elapsed / duration)
            f = f * f * (3 - 2 * f)                         # smoothstep
            self.send_q(tuple(a + (b - a) * f for a, b in zip(q_from, q_to)))
            if self.reset_requested and self.busy:
                raise Abort("reset")
        self.send_q(q_to)

    def move_cartesian(self, p_from, p_to, duration: float, pitch: float = math.pi / 2,
                       q1_hint: float = 0.0) -> None:
        n = max(2, int(duration * 5))
        qs = []
        for i in range(1, n + 1):
            f = i / n
            p = tuple(a + (b - a) * f for a, b in zip(p_from, p_to))
            q = K.inverse(p, pitch, q1_hint)
            if q is None:
                raise RuntimeError(f"IK failed at {p}")
            qs.append(q)
        for q in qs:
            self.move_joints(q, duration / n)

    # ------------------------------------------------------------------ Pi camera AprilTag detections
    def on_tags(self, msg: EntityPoses) -> None:
        t = self.now()
        with self.lock:
            for name, p in zip(msg.names, msg.poses):
                lst = self.tag_samples.setdefault(name, [])
                lst.append((t, (p.position.x, p.position.y, p.position.z)))
                del lst[:-30]

    def look_for_item(self, item_id: str, timeout: float = 6.0) -> Optional[Tuple[float, float, float]]:
        """Wait (arm stowed, so it does not block the camera) for a stable camera estimate of the item (base_link)."""
        end = self.now() + timeout
        while True:
            with self.lock:
                samples = list(self.tag_samples.get(item_id, []))
            est = V.fuse(samples, self.now())
            if est is not None or self.now() >= end:
                return est
            self.sleep_sim(0.2)

    # ------------------------------------------------------------------ basket (rear cargo basket + load sensor)
    def on_basket(self, msg: Contacts) -> None:
        """Contact sensor on the basket floor and guide rails: remember which item model touches it, and when."""
        t = self.now()
        pts: Dict[str, List[Tuple[float, float]]] = {}
        for c in msg.contacts:
            for name in (c.collision1.name, c.collision2.name):
                model = name.split("::", 1)[0]
                if model and model != self.robot:
                    pts.setdefault(model, []).extend((p.x, p.y) for p in c.positions)
        with self.lock:
            for model, xy in pts.items():
                self.basket_seen[model] = t
                if xy:
                    self.basket_touch[model] = (sum(p[0] for p in xy) / len(xy), sum(p[1] for p in xy) / len(xy))

    def item_in_basket(self, item_id: str, within: float = 1.0) -> bool:
        with self.lock:
            last = self.basket_seen.get(item_id)
        return last is not None and self.now() - last <= within

    def wait_basket(self, item_id: str, present: bool, timeout: float = 2.0) -> bool:
        """Wait (simulation time) until the load sensor reports the item present / gone."""
        end = self.now() + timeout
        while True:
            if self.item_in_basket(item_id) == present:
                return True
            if self.now() >= end:
                return False
            self.sleep_sim(0.1)

    def locate_in_basket(self, item_id: str) -> Tuple[float, float]:
        """Where is the loose item on the basket floor? Centre of the load sensor's contact points (a tactile
        floor), in base_link, clamped to the lane the item can physically be in."""
        with self.lock:
            touch = self.basket_touch.get(item_id)
        rp = self.robot_pose()
        if touch is None or rp is None:
            return K.BASKET_X, 0.0
        x, y, _ = self.world_to_base((touch[0], touch[1], 0.0), rp)
        lo, hi = K.BASKET_ITEM_X_RANGE
        return max(lo, min(hi, x)), max(-0.01, min(0.01, y))

    def swing_turret(self, q1_to: float, duration: float = 3.0) -> None:
        """Go to the tucked pose on the current side, then turn only the turret (a held item stays inside the
        robot footprint during the swing)."""
        side = K.BASKET_YAW if abs(self.cmd_q[0] - K.BASKET_YAW) < abs(self.cmd_q[0]) else 0.0
        self.move_joints(K.tuck(side), 2.0)
        if abs(q1_to - side) > 1e-3:
            self.move_joints(K.tuck(q1_to), duration)

    def basket_targets(self):
        """Settle above the pocket. No sag correction here: the arm servos have an integral term, so the hand
        reaches its command in this short, folded pose; a correction measured while the arm still settles only
        shifts the item onto the pocket edge (seen in Gazebo: the item tipped over)."""
        self.sleep_sim(0.8)
        return K.BASKET_POINT, K.BASKET_ABOVE_POINT

    @staticmethod
    def basket_column(x: float = K.BASKET_X, y: float = 0.0):
        """(clear, above, floor) grasp points straight above each other at basket position x, y."""
        return ((x, y, K.BASKET_CLEAR_POINT[2]), (x, y, K.BASKET_ABOVE_POINT[2]), (x, y, K.BASKET_POINT[2]))

    def basket_approach(self, x: float = K.BASKET_X, y: float = 0.0) -> None:
        """From the tucked pose on the basket side, straight lines only: down over the basket, then to the point
        above the item. (A joint-space move here swings the hand out behind the car and flings the item.)"""
        clear, above, _ = self.basket_column(x, y)
        self.move_cartesian(K.forward(K.tuck(K.BASKET_YAW)), clear, 2.0, q1_hint=K.BASKET_YAW)
        self.move_cartesian(clear, above, 1.4, q1_hint=K.BASKET_YAW)

    def basket_exit(self, point) -> None:
        """Straight up out of the basket to the tucked pose (fingers never sweep through the item)."""
        clear = (point[0], point[1], K.BASKET_CLEAR_POINT[2])
        self.move_cartesian(point, clear, 2.0, q1_hint=K.BASKET_YAW)
        self.move_cartesian(clear, K.forward(K.tuck(K.BASKET_YAW)), 1.6, q1_hint=K.BASKET_YAW)

    def put_in_basket(self) -> None:
        """The hand holds the item somewhere in front of the robot: swing round, lower it into the basket pocket,
        let go and back out. The item then rides loose in the basket."""
        q_above = K.inverse(K.BASKET_ABOVE_POINT, q1_hint=K.BASKET_YAW)
        if q_above is None:
            raise RuntimeError("basket unreachable")
        self.swing_turret(K.BASKET_YAW)
        self.basket_approach()
        point, above = self.basket_targets()
        point = self.guarded_descent(above, point)
        self.send_grip(GRIP_OPEN)
        self.sleep_sim(1.5)
        self.in_basket = True
        # straight up until the open fingers are well clear of the item, THEN swing: a joint-space move from
        # down here sweeps the fingertips through the item and knocks it over (seen in Gazebo)
        self.basket_exit(point)
        self.swing_turret(0.0)
        self.move_joints(K.STOW, 2.5)

    def guarded_descent(self, above, point):
        """Lower the held item into the basket in 5 mm steps and stop as soon as the load sensor feels it touch
        down (or 2 cm below the nominal point). Returns where the hand was sent."""
        lowest = (point[0], point[1], point[2] - BASKET_OVERTRAVEL)
        steps = max(2, int(round((above[2] - lowest[2]) / GUARD_STEP)))
        p_prev = above
        item = self.holding_item
        for i in range(1, steps + 1):
            f = i / steps
            p = tuple(a + (b - a) * f for a, b in zip(above, lowest))
            self.move_cartesian(p_prev, p, 0.25, q1_hint=K.BASKET_YAW)
            p_prev = p
            if p[2] <= point[2] + 0.03 and self.item_in_basket(item, within=0.15):
                self.get_logger().info(f"[{self.robot}] load sensor: touch-down at hand z={p[2]:.3f}")
                self.sleep_sim(0.3)                  # let it settle on the floor
                return p
        self.sleep_sim(0.5)
        return p_prev

    def take_from_basket(self, item_id: str) -> Tuple[bool, str]:
        """Pick the item back out of the basket (open hand down over the pocket, close, lift, swing to the front)."""
        q_above = K.inverse(K.BASKET_ABOVE_POINT, q1_hint=K.BASKET_YAW)
        if q_above is None:
            return False, "basket unreachable"
        for attempt in range(1, self.max_attempts + 1):
            self.send_grip(GRIP_OPEN)
            bx, by = self.locate_in_basket(item_id)
            bx -= BASKET_GRASP_BIAS
            self.feedback_log(f"load sensor: item at ({bx:.3f}, {by:.3f}) in the basket")
            self.swing_turret(K.BASKET_YAW)
            self.basket_approach(bx, by)
            _, above, point = self.basket_column(bx, by)
            self.sleep_sim(0.8)
            self.move_cartesian(above, point, 1.8, q1_hint=K.BASKET_YAW)
            self.sleep_sim(0.4)
            self.send_grip(GRIP_CLOSED)
            w = self.wait_grip_settled()
            if not (ITEM_WIDTH - 0.02 <= w <= ITEM_WIDTH + 0.02):
                self.event("delivery_failure", "warn", f"basket grasp miss attempt {attempt} (width {w:.3f})", item_id)
                self.send_grip(GRIP_OPEN)
                self.sleep_sim(1.0)
                self.basket_exit(point)
                continue
            # the item stands on the basket floor right now: the hand height tells where the item sits in the grip
            hand_z = K.forward(self.current_q())[2]
            self.item_below_hand = max(-0.03, min(0.03, hand_z - (K.BASKET_FLOOR_Z + K.ITEM_HALF_HEIGHT)))
            self.feedback_log(f"item centre {self.item_below_hand * 1000:.0f} mm below the grasp point")
            self.basket_exit(point)
            self.in_basket = False
            if not self.wait_basket(item_id, present=False, timeout=1.5):
                self.event("delivery_failure", "warn", f"item still on the basket floor after lift, attempt {attempt}",
                           item_id)
                self.send_grip(GRIP_OPEN)
                self.sleep_sim(1.0)
                self.in_basket = True
                continue
            self.swing_turret(0.0)
            w = self.gripper_width()
            if not (ITEM_WIDTH - 0.02 <= w <= ITEM_WIDTH + 0.02):
                return False, f"ITEM_LOST: gripper width {w:.3f} after the turret swing"
            return True, "ok"
        return False, f"BASKET_GRASP_FAILED after {self.max_attempts} attempts"

    def feedback_log(self, text: str) -> None:
        self.get_logger().info(f"[{self.robot}] {text}")

    def wait_grip_settled(self) -> float:
        self.sleep_sim(1.5)
        w_prev = -1.0
        for _ in range(8):                       # wait until the finger gap stops changing
            w = self.gripper_width()
            if abs(w - w_prev) < 0.0004:
                break
            w_prev = w
            self.sleep_sim(0.4)
        return self.gripper_width()

    def stow_now(self) -> None:
        try:
            self.set_status("MOVING")
            if self.holding_item and not self.in_basket:
                self.put_in_basket()
            else:
                self.move_joints(K.STOW, 4.0)
            if not self.holding_item or self.in_basket:
                self.send_grip(GRIP_OPEN)
            self.sleep_sim(1.0)
            self.set_status("CARRYING" if self.holding_item else "STOWED")
        except Abort:
            pass

    def feedback(self, goal_handle, phase: str, progress: float) -> None:
        fb = PickPlace.Feedback()
        fb.phase, fb.progress = phase, float(progress)
        goal_handle.publish_feedback(fb)
        self.get_logger().info(f"[{self.robot}] {phase}")

    # ------------------------------------------------------------------ geometry from ground truth
    def robot_pose(self) -> Optional[Tuple[float, float, float]]:
        with self.lock:
            p = self.gt.get(self.robot)
        return (p[0], p[1], p[3]) if p else None

    def world_to_base(self, pw: Tuple[float, float, float], rp) -> Tuple[float, float, float]:
        c, s = math.cos(-rp[2]), math.sin(-rp[2])
        rx, ry = pw[0] - rp[0], pw[1] - rp[1]
        return (c * rx - s * ry, s * rx + c * ry, pw[2])

    def item_world(self, item_id: str) -> Optional[Tuple[float, float, float]]:
        with self.lock:
            p = self.gt.get(item_id)
        if p:
            return (p[0], p[1], p[2])
        it = L.ITEMS[item_id]
        return (it.x, it.y, it.z)

    # ------------------------------------------------------------------ action
    def execute(self, goal_handle):
        goal = goal_handle.request
        result = PickPlace.Result()
        self.busy = True
        self.manip_pub.publish(Bool(data=True))
        try:
            self.sleep_sim(0.8)                     # let the base come to a halt
            if goal.mode == "pick":
                ok, msg = self.do_pick(goal_handle, goal.item_id)
            elif goal.mode == "place":
                ok, msg = self.do_place(goal_handle, goal.item_id, goal.station_id)
            else:
                ok, msg = False, f"unknown mode {goal.mode}"
        except Abort as e:
            ok, msg = False, f"aborted ({e})"
        except Exception as e:                       # noqa: BLE001
            self.get_logger().error(f"manipulation error: {e!r}")
            ok, msg = False, f"error: {e!r}"
        if goal_handle.is_cancel_requested:
            ok, msg = False, "cancelled"
        try:
            if self.holding_item and not self.in_basket:
                self.put_in_basket()                # never drive with an item dangling in the hand
            else:
                self.move_joints(K.STOW, 3.0)
            self.sleep_sim(0.8)
        except Abort:
            pass
        except Exception as e:                       # noqa: BLE001
            self.get_logger().error(f"recovery to stow failed: {e!r}")
        self.set_status("CARRYING" if self.holding_item else ("STOWED" if ok else "FAULT"))
        result.success, result.message, result.gripper_width = ok, msg, float(self.gripper_width())
        self.busy = False
        self.manip_pub.publish(Bool(data=False))
        (goal_handle.succeed if ok else goal_handle.abort)()
        return result

    def check_cancel(self, gh) -> None:
        if gh.is_cancel_requested:
            raise Abort("cancelled")

    # ------------------------------------------------------------------ pick: shelf -> hand -> basket
    def do_pick(self, gh, item_id: str) -> Tuple[bool, str]:
        self.set_status("PICKING")
        for attempt in range(1, self.max_attempts + 1):
            self.check_cancel(gh)
            rp = self.robot_pose()
            if rp is None:
                return False, "no robot ground-truth pose"
            iw = self.item_world(item_id)
            truth = self.world_to_base(iw, rp)                 # simulator answer: used only to log the camera error
            if self.use_vision:
                if attempt > 1:
                    self.move_joints(K.STOW, 2.5)               # get the arm out of the camera's view
                    self.sleep_sim(0.5)
                seen = self.look_for_item(item_id)
                if seen is None:
                    self.event("pickup_failure", "warn", f"{item_id} not seen by the Pi camera", item_id)
                    return False, f"ITEM_NOT_SEEN: no stable AprilTag detection of {item_id}"
                err = math.dist(seen, truth)
                self.feedback_log(f"Pi camera: {item_id} at ({seen[0]:.3f},{seen[1]:.3f},{seen[2]:.3f}), "
                                  f"{err * 100:.1f} cm from the simulator's pose")
                tgt = seen
            else:
                home = L.ITEMS[item_id]
                if abs(iw[2] - home.z) > 0.05 or math.hypot(iw[0] - home.x, iw[1] - home.y) > 0.20:
                    return False, (f"ITEM_DISPLACED: {item_id} is at ({iw[0]:.2f},{iw[1]:.2f},{iw[2]:.2f}), "
                                   "not on its shelf slot")
                tgt = truth
            self.feedback(gh, f"attempt {attempt}: target in base frame ({tgt[0]:.2f},{tgt[1]:.2f},{tgt[2]:.2f})", 0.05)
            if abs(tgt[0] - NOMINAL_REACH) > REACH_TOLERANCE or abs(tgt[1]) > LATERAL_TOLERANCE:
                return False, (f"MISALIGNED: item at ({tgt[0]:.3f},{tgt[1]:.3f}) in the base frame, "
                               f"expected ({NOMINAL_REACH:.2f}, 0.00)")
            if K.inverse(tgt) is None:
                return False, f"item unreachable from here (base frame {tgt[0]:.2f},{tgt[1]:.2f},{tgt[2]:.2f})"
            ux, uy = radial(tgt)
            safe = (tgt[0] - 0.20 * ux, tgt[1] - 0.20 * uy, tgt[2] + 0.16)
            pre = (tgt[0] - 0.10 * ux, tgt[1] - 0.10 * uy, tgt[2])
            q_safe = K.inverse(safe)
            if q_safe is None:
                return False, "safe pose unreachable"
            self.send_grip(GRIP_OPEN)
            self.feedback(gh, "raising arm", 0.15)
            self.move_joints(q_safe, 3.0)
            self.feedback(gh, "pre-grasp", 0.3)
            self.move_cartesian(safe, pre, 1.6)
            self.sleep_sim(0.5)                      # settle, then measure how far the arm hangs below its command
            measured = K.forward(self.current_q())
            tgt = K.sag_corrected(tgt, pre, measured)
            pre = K.sag_corrected(pre, pre, measured)
            self.feedback(gh, "approach", 0.45)
            self.move_cartesian(pre, tgt, 1.8)
            self.sleep_sim(0.5)
            self.feedback(gh, "closing gripper", 0.55)
            self.send_grip(GRIP_CLOSED)
            w = self.wait_grip_settled()
            if not (ITEM_WIDTH - 0.02 <= w <= ITEM_WIDTH + 0.02):
                self.get_logger().warn(f"[{self.robot}] grasp miss: gripper width {w:.3f}")
                self.send_grip(GRIP_OPEN)
                self.sleep_sim(1.0)
                self.move_cartesian(tgt, pre, 1.2)
                self.move_joints(q_safe, 2.0)
                self.event("pickup_failure", "warn", f"grasp miss attempt {attempt} (width {w:.3f})", item_id)
                continue
            self.feedback(gh, "lifting", 0.65)
            lift = (tgt[0], tgt[1], tgt[2] + 0.06)
            back = (tgt[0] - 0.14 * ux, tgt[1] - 0.14 * uy, tgt[2] + 0.06)
            self.move_cartesian(tgt, lift, 1.2)
            self.feedback(gh, "retracting", 0.75)
            self.move_cartesian(lift, back, 2.4)
            w = self.gripper_width()
            if not (ITEM_WIDTH - 0.02 <= w <= ITEM_WIDTH + 0.02):
                self.event("pickup_failure", "warn", f"item slipped while retracting (width {w:.3f})", item_id)
                self.send_grip(GRIP_OPEN)
                self.sleep_sim(1.0)
                self.move_joints(q_safe, 2.5)
                continue
            self.holding_item = item_id
            self.in_basket = False
            self.feedback(gh, "putting the item in the basket", 0.85)
            self.put_in_basket()
            ok, why = self.verify_carry(item_id)
            if ok:
                self.set_status("CARRYING")
                return True, "item picked and stowed in the basket"
            # the item left the hand on the way to the basket: it is not on the shelf any more, so no retry
            self.get_logger().warn(f"[{self.robot}] pick verification failed: {why}")
            self.event("pickup_failure", "warn", f"verification failed attempt {attempt}: {why}", item_id)
            self.holding_item = ""
            self.in_basket = False
            return False, f"ITEM_LOST: {why}"
        return False, f"pick failed after {self.max_attempts} attempts"

    def verify_carry(self, item_id: str) -> Tuple[bool, str]:
        """The basket load sensor must feel the item, and the hand must be empty."""
        if not self.wait_basket(item_id, present=True, timeout=2.0):
            return False, "basket load sensor does not detect the item"
        w = self.gripper_width()
        if w < 0.10:
            return False, f"gripper did not open in the basket (width {w:.3f})"
        return True, "ok"

    # ------------------------------------------------------------------ place: basket -> hand -> packing table
    def do_place(self, gh, item_id: str, station_id: str) -> Tuple[bool, str]:
        self.set_status("PLACING")
        rp = self.robot_pose()
        if rp is None:
            return False, "no robot ground-truth pose"
        if not self.wait_basket(item_id, present=True, timeout=2.0):
            self.event("delivery_failure", "warn", "item lost before placing: not in the basket", item_id)
            self.holding_item = ""
            self.in_basket = False
            return False, "ITEM_LOST: basket load sensor does not detect the item"
        px, py, pz = L.station_place_point(station_id)
        tgt = self.world_to_base((px, py, pz + 0.015), rp)
        safe = (tgt[0] - 0.20, tgt[1] * 0.5, tgt[2] + 0.18)
        pre = (tgt[0] - 0.10, tgt[1], tgt[2] + PLACE_HOVER)
        hover = (tgt[0], tgt[1], tgt[2] + PLACE_HOVER)
        lowest = (tgt[0], tgt[1], tgt[2] - PLACE_OVERTRAVEL)
        q_safe, q_tgt = K.inverse(safe), K.inverse(lowest)
        if q_safe is None or q_tgt is None or K.inverse(pre) is None:
            return False, f"station unreachable (target {tgt[0]:.2f},{tgt[1]:.2f},{tgt[2]:.2f})"
        self.feedback(gh, "taking the item out of the basket", 0.1)
        ok, why = self.take_from_basket(item_id)
        if not ok:
            if why.startswith("ITEM_LOST"):
                self.holding_item = ""
                self.in_basket = False
            self.event("delivery_failure", "warn", why, item_id)
            return False, why
        self.feedback(gh, "raising arm", 0.3)
        self.move_joints(q_safe, 3.0)
        w = self.gripper_width()
        if w < ITEM_WIDTH - 0.025:
            self.holding_item = ""
            return False, f"ITEM_LOST: gripper closed to {w:.3f} while raising the arm"
        self.feedback(gh, "pre-place", 0.45)
        self.move_cartesian(safe, pre, 1.6)
        self.feedback(gh, "approach", 0.6)
        self.move_cartesian(pre, hover, 1.8)       # over the table with the item well clear of the table top
        self.feedback(gh, "lowering until the item touches the table", 0.7)
        # release height: item bottom PLACE_DROP above the table, from where the item sat in the grip in the basket
        release_z = pz + PLACE_DROP + self.item_below_hand
        lowest = (tgt[0], tgt[1], max(lowest[2], release_z))
        tgt = self.descend_until_contact(hover, lowest)
        self.feedback(gh, "releasing", 0.75)
        self.send_grip(GRIP_OPEN)
        self.sleep_sim(2.0)
        self.holding_item = ""
        self.feedback(gh, "retracting", 0.85)
        back = (tgt[0] - 0.14, tgt[1], tgt[2] + 0.05)
        self.move_cartesian(tgt, back, 1.6)
        self.move_joints(K.STOW, 3.0)
        self.sleep_sim(1.2)
        ok, why = self.verify_placed(item_id, station_id)
        if ok:
            return True, "item delivered"
        self.event("delivery_failure", "warn", f"delivery verification failed: {why}", item_id)
        return False, why

    def descend_until_contact(self, start, lowest):
        """Lower the hand in small steps until the held item touches the table. Two contact signals, as on a real
        arm: (1) tracking error - the item rests on the table, so the joint encoders (forward kinematics) stay
        above the commanded height; (2) the finger gap changes because the item starts to slide in the grip.
        Returns the point at which to open the hand."""
        steps = max(2, int(round((start[2] - lowest[2]) / PLACE_STEP)))
        w0 = self.gripper_width()
        p_prev = start
        for i in range(1, steps + 1):
            f = i / steps
            p = tuple(a + (b - a) * f for a, b in zip(start, lowest))
            self.move_cartesian(p_prev, p, 0.2)
            p_prev = p
            self.sleep_sim(0.15)
            lag = K.forward(self.current_q())[2] - p[2]
            dw = abs(self.gripper_width() - w0)
            self.get_logger().info(f"[{self.robot}] place descent z={p[2]:.3f} lag={lag * 1000:.1f} mm dw={dw * 1000:.1f}")
            if lag > CONTACT_LAG or dw > GRIP_SLIP:
                self.feedback_log(f"table contact at z={p[2]:.3f}: tracking lag {lag * 1000:.1f} mm, "
                                  f"finger gap change {dw * 1000:.1f} mm")
                return p
        self.sleep_sim(0.4)
        return p_prev

    def verify_placed(self, item_id: str, station_id: str) -> Tuple[bool, str]:
        """Referee check: the simulator's item pose must be on the packing table (and not in the basket)."""
        st = L.STATIONS[station_id]
        iw = self.item_world(item_id)
        if iw is None:
            return False, "no ground truth for item"
        on_table = (abs(iw[0] - st.x) <= L.TABLE_WIDTH / 2 + 0.02 and st.table_y0 <= iw[1] <= st.table_y1 + 0.02
                    and L.SHELF_TOP_Z - 0.01 <= iw[2] <= L.SHELF_TOP_Z + 0.10)
        if not on_table:
            return False, f"item not on table {station_id} (at {iw[0]:.2f},{iw[1]:.2f},{iw[2]:.2f})"
        if self.item_in_basket(item_id, within=0.5):
            return False, "basket load sensor still detects the item"
        if self.gripper_width() < 0.10:
            return False, "gripper did not open"
        return True, "ok"

    def event(self, category: str, severity: str, detail: str, item_id: str = "") -> None:
        e = WarehouseEvent()
        e.stamp = self.get_clock().now().to_msg()
        e.category, e.severity, e.robot_id, e.detail = category, severity, self.robot, detail
        self.event_pub.publish(e)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmController()
    ex = MultiThreadedExecutor(num_threads=4)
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
