"""Battery, charging, LiDAR docking and obstacle reactions of the robot agent.

Mixed into ``RobotAgent``.  The battery model integrates what the robot is really doing, the charge cycle uses the same
reservation protocol as an order, and a dock only counts as successful when the LiDAR confirms the pose.
"""
import math
import time
from dataclasses import replace
from typing import Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from warehouse_common import battery as B
from warehouse_common import docking as D
from warehouse_common import layout as L
from warehouse_common import routes as RT
from warehouse_common import safety as SF
from warehouse_common import scheduler as S
from warehouse_robot_interfaces.msg import Order, RobotStatus, SafetyState

from .agent_types import (BatteryInterrupt, CHARGING, DOCKING, DROPPING, FAULTED, IDLE, NAV_CHARGER, OrderAbort, PICKING,
                          RECOVERING, TaskFailed, UNDOCKING, WAIT_CHARGER)

LEVEL_EVENTS = {B.LOW: ("battery_low", "warn"), B.URGENT: ("battery_urgent", "warn"),
                B.CRITICAL: ("battery_critical", "error"), B.DEPLETED: ("battery_depleted", "error")}
LEVEL_ORDER = (B.NORMAL, B.LOW, B.URGENT, B.CRITICAL, B.DEPLETED)
NO_NEW_WORK_LEVELS = (B.URGENT, B.CRITICAL, B.DEPLETED)
MOVING_SPEED = 0.02             # m/s
MAX_ENERGY_DT = 2.0             # s; longer gaps are a paused or starved process
SCAN_MAX_AGE = 1.0              # s
SAFETY_MAX_AGE = 2.0            # s
UNDOCK_SPEED = 0.08             # m/s
UNDOCK_TIMEOUT = 25.0           # s
BAY_RADIUS = 0.6                # m
STATION_DOCK_APPROACH = 0.25    # m
STATION_DOCK_FINE = 0.10        # m
STATION_DOCK_TIMEOUT = 25.0     # s


class EnergyMixin:
    # ================================================================== set-up
    def init_energy(self) -> None:
        defaults = B.BatteryParams()
        for name, value in (("battery_capacity_wh", defaults.capacity_wh), ("battery_idle_w", defaults.idle_w),
                            ("battery_waiting_w", defaults.waiting_w), ("battery_moving_base_w", defaults.moving_base_w),
                            ("battery_moving_w_per_mps", defaults.moving_w_per_mps),
                            ("battery_manipulating_w", defaults.manipulating_w), ("battery_charge_w", defaults.charge_w),
                            ("battery_reserve_fraction", defaults.reserve_fraction), ("initial_battery_pct", 100.0),
                            ("charge_target_pct", 90.0), ("charge_retry_after", 20.0), ("replan_after", 8.0)):
            self.declare_parameter(name, value)
        g = lambda n: float(self.get_parameter(n).value)     # noqa: E731
        self.battery_params = B.BatteryParams(
            g("battery_capacity_wh"), g("battery_idle_w"), g("battery_waiting_w"), g("battery_moving_base_w"),
            g("battery_moving_w_per_mps"), g("battery_manipulating_w"), g("battery_charge_w"),
            g("battery_reserve_fraction"))
        self.charge_target_pct, self.charge_retry_after = g("charge_target_pct"), g("charge_retry_after")
        self.replan_after = g("replan_after")
        self.reset_energy()
        self.scan_msg: Optional[LaserScan] = None
        self.scan_time = -1e9
        self.safety: Optional[SafetyState] = None
        self.safety_time = -1e9
        self.blocked_since: Optional[float] = None
        self.last_replan = -1e9
        self.last_odom_t: Optional[float] = None
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data, callback_group=self.cb)
        self.create_subscription(Odometry, "odom", self.on_odom, 10, callback_group=self.cb)
        self.create_subscription(SafetyState, "safety", self.on_safety, 10, callback_group=self.cb)
        self.create_timer(0.2, self.energy_tick, callback_group=self.cb)

    def reset_energy(self) -> None:
        pct = float(self.get_parameter("initial_battery_pct").value)
        self.batt = B.BatteryModel.at_percent(self.battery_params, pct)
        self.batt_level_seen = self.batt.level
        self.last_energy_t: Optional[float] = None
        self.charging = False
        self.charger_id = ""
        self.charge_cycle_active = False
        self.charge_requested = False               # an order was handed back: charge next, whatever the level says
        self.charge_retry_at = -1e9
        self.battery_safe_tasks = 0
        self.order_went_critical = False
        self.order_picked = False
        self.order_continue_announced = False

    # ================================================================== sensor inputs
    def on_scan(self, msg: LaserScan) -> None:
        self.scan_msg, self.scan_time = msg, self.now()

    def on_odom(self, msg: Odometry) -> None:
        t = self.now()
        self.speed = abs(msg.twist.twist.linear.x)
        if self.last_odom_t is not None:
            self.distance += self.speed * max(0.0, min(MAX_ENERGY_DT, t - self.last_odom_t))
        self.last_odom_t = t

    def on_safety(self, msg: SafetyState) -> None:
        was_stopped = self.safety is not None and self.safety.zone == "STOP"
        self.safety, self.safety_time = msg, self.now()
        if msg.zone == "STOP" and not was_stopped and self.nav_status == "NAVIGATING":
            what = msg.nearest_type or "obstacle"
            self.event("obstacle_yield", "warn", f"{self.robot} stopped for {what} {msg.nearest_distance:.2f} m away",
                       msg.nearest_distance)
        self.blocked_since = (self.blocked_since if self.blocked_since is not None else self.now()) \
            if msg.path_blocked else None

    def safety_fresh(self) -> bool:
        return self.safety is not None and self.now() - self.safety_time < SAFETY_MAX_AGE

    def yielding(self) -> bool:
        """An obstacle is holding the robot up, so waiting now is not a navigation failure."""
        return self.safety_fresh() and (self.safety.zone == "STOP" or self.safety.path_blocked)

    def must_hold(self) -> bool:
        """A person, forklift or other obstacle is in the way: pause the goal and wait (see safety.hold_for_obstacle)."""
        if not self.safety_fresh():
            return False
        s = self.safety
        return SF.hold_for_obstacle(s.zone, s.path_blocked, s.nearest_type, s.nearest_distance)

    def replan_due(self) -> bool:
        if not self.safety_fresh() or self.blocked_since is None:
            return False
        now = self.now()
        return now - self.blocked_since >= self.replan_after and now - self.last_replan >= self.replan_after

    def note_replan(self, label: str) -> None:
        self.last_replan = self.now()
        what = self.safety.nearest_type or "obstacle"
        self.event("dynamic_replan", "warn", f"{self.robot} replanning to {label}: {what} keeps blocking the path")

    # ================================================================== battery
    def battery_activity(self) -> str:
        if self.charging:
            return B.CHARGING
        if self.state in (PICKING, DROPPING) or self.arm_status in ("PICKING", "PLACING"):
            return B.MANIPULATING
        if self.speed > MOVING_SPEED:
            return B.MOVING
        return B.IDLE if self.state == IDLE else B.WAITING

    def energy_tick(self) -> None:
        t = self.now()
        if self.last_energy_t is not None:
            dt = max(0.0, min(MAX_ENERGY_DT, t - self.last_energy_t))
            self.batt = self.batt.step(dt, self.battery_activity(), self.speed)
            self.note_battery_level()
        self.last_energy_t = t

    def note_battery_level(self) -> None:
        level = self.batt.level
        if level in (B.CRITICAL, B.DEPLETED):
            self.order_went_critical = True
        if level == self.batt_level_seen:
            return
        worse = LEVEL_ORDER.index(level) > LEVEL_ORDER.index(self.batt_level_seen)
        self.batt_level_seen = level
        if worse:
            category, severity = LEVEL_EVENTS[level]
            self.event(category, severity, f"{self.robot} battery {level} at {self.batt.percent:.0f}%", self.batt.percent)

    def charge_needed(self) -> bool:
        if self.charge_cycle_active or self.now() < self.charge_retry_at:
            return False
        with self.lock:
            idle = self.order is None and not self.queue
        return self.charge_requested or B.needs_charge(self.batt, idle)

    def refuses_new_work(self) -> bool:
        return self.charge_cycle_active or self.charge_requested or self.batt.level in NO_NEW_WORK_LEVELS

    def estimate_eta(self) -> float:
        order = self.order
        if order is None or self.pose is None:
            return 0.0
        if self.order_picked:
            drop = L.station_drop_pose(self.cur_station or order.station_id)
            return math.dist(self.pose[:2], drop[:2]) / S.NOMINAL_SPEED + S.PLACE_TIME
        return S.service_time(self.pose[:2], order.item_id, order.station_id)

    def fill_energy_status(self, m: RobotStatus) -> None:
        batt = self.batt
        m.battery, m.battery_level = float(batt.percent), batt.level
        m.battery_capacity_wh, m.power_w = float(batt.params.capacity_wh), float(batt.power_w)
        m.time_to_empty_s, m.time_to_full_s = float(batt.time_to_empty_s), float(batt.time_to_full_s)
        m.energy_used_wh, m.energy_recovered_wh = float(batt.energy_used_wh), float(batt.energy_recovered_wh)
        m.charging, m.charger_id, m.battery_safe_tasks = self.charging, self.charger_id, self.battery_safe_tasks
        fresh = self.safety_fresh()
        m.safety_zone = self.safety.zone if fresh else "CLEAR"
        m.nearest_obstacle = self.safety.nearest_type if fresh else ""
        m.nearest_obstacle_distance = float(self.safety.nearest_distance) if fresh else -1.0
        m.speed_scale = float(self.safety.speed_scale) if fresh else 1.0
        m.eta_s = float(self.estimate_eta())

    # ================================================================== finish the order or charge first?
    def begin_order_energy(self) -> None:
        self.order_went_critical = self.batt.level in (B.CRITICAL, B.DEPLETED)
        self.order_picked = False
        self.order_continue_announced = False

    def remaining_order_wh(self, order: Order) -> float:
        if self.order_picked:
            drop = L.station_drop_pose(self.cur_station or order.station_id)
            return B.energy_for_task(self.battery_params, math.dist(self.pose[:2], drop[:2]), S.PLACE_TIME)
        return B.energy_for_task(self.battery_params, sum(S.order_distance(self.pose[:2], order.item_id, order.station_id)))

    def battery_checkpoint(self, order: Order) -> None:
        """Raises BatteryInterrupt when the robot should hand the order back and charge."""
        drop = L.station_drop_pose(order.station_id)
        to_charger = B.energy_for_task(self.battery_params, S.distance_to_charger(drop[:2]), 0.0)
        slack = order.deadline - self.now() - self.estimate_eta()
        decision = B.decide_continuation(self.batt, self.remaining_order_wh(order), to_charger, slack, self.order_picked)
        if decision.action == B.INTERRUPT:
            raise BatteryInterrupt(decision.reason)
        if self.batt.level != B.NORMAL and not self.order_continue_announced:
            self.order_continue_announced = True
            self.event("task_continue", "info", f"{self.robot} finishes {order.order_id} before charging at "
                       f"{self.batt.percent:.0f}%: {decision.reason}", self.batt.percent)

    def interrupt_order(self, order: Order, reason: str) -> None:
        self.event("task_interrupted", "warn", f"{self.robot} hands {order.order_id} back to charge at "
                   f"{self.batt.percent:.0f}%: {reason}", self.batt.percent, order.order_id)
        self.update_order("PENDING", f"battery_interrupt:{reason}", order.order_id)
        self.charge_requested = True
        self.prereserved_for = ""
        unused = [h for h in self.held if h in L.ZONES or h in L.CROSS_CELLS]
        if unused:
            self.release_resources(unused)
        self.order = None
        self.set_state_force(IDLE)
        self.nav_status = "IDLE"

    def note_battery_safe_delivery(self, order: Order) -> None:
        if not self.order_went_critical:
            self.battery_safe_tasks += 1
            self.event("battery_safe_task", "info", f"{self.robot} delivered {order.order_id} with "
                       f"{self.batt.percent:.0f}% left", self.batt.percent, order.order_id)

    def requeue_waiting_orders(self) -> None:
        with self.lock:
            waiting, self.queue = list(self.queue), []
        for order in waiting:
            self.update_order("PENDING", "battery_interrupt:robot leaving to charge", order.order_id)

    # ================================================================== charge cycle
    def charge_cycle(self) -> None:
        self.charge_cycle_active = True
        try:
            self.requeue_waiting_orders()
            self.run_charge_sequence()
            self.charge_requested = False
        except TaskFailed as e:
            self.get_logger().error(f"[{self.robot}] charge cycle failed: {e.kind}: {e.detail}")
            self.charge_retry_at = self.now() + self.charge_retry_after
            self.abandon_charger()
        finally:
            self.charging = False
            self.charger_id = ""
            self.charge_cycle_active = False

    def choose_charger(self) -> str:
        free = {s.zone_id for s in (self.traffic.stations if self.traffic else []) if s.owner == "" and not s.queue}
        return next((c for c in L.CHARGERS if c in free), next(iter(L.CHARGERS)))

    def run_charge_sequence(self) -> None:
        cid = self.choose_charger()
        charger = L.CHARGERS[cid]
        self.event("charge_requested", "warn", f"{self.robot} requests {cid} at {self.batt.percent:.0f}%",
                   self.batt.percent)
        self.go_to_private_bay()
        self.set_state_force(WAIT_CHARGER)
        route = RT.route_cells(self.pose[:2], charger.approach[:2])
        self.acquire([cid] + route, self.batt.percent, WAIT_CHARGER, "charger")
        self.charger_id = cid
        self.event("charger_reserved", "info", f"{cid} reserved for {self.robot}")
        self.set_state(NAV_CHARGER)
        self.drive_route(*charger.approach, f"charger {cid}", NAV_CHARGER, pos_tol=0.35)
        self.set_state(DOCKING)
        self.dock_at_charger(cid)
        self.charge_to_target(cid)
        self.undock()
        self.leave_charger(cid)

    def go_to_private_bay(self) -> None:
        self.set_state_force(NAV_CHARGER)
        if math.dist(self.pose[:2], L.bay_pose(self.robot)[:2]) > BAY_RADIUS:
            self.retreat_to_bay(NAV_CHARGER)
        stations = [h for h in self.held if h in L.STATIONS]
        if stations:
            self.station_to_release = None
            self.release_resources(stations)

    def charge_to_target(self, cid: str) -> None:
        self.set_state(CHARGING)
        self.nav_status = "IDLE"
        self.goal, self.destination = None, cid
        self.align_pub.publish(Twist())
        recovered_before = self.batt.energy_recovered_wh
        self.charging = True
        self.event("charge_started", "info", f"{self.robot} charging at {cid} from {self.batt.percent:.0f}%",
                   self.batt.percent)
        while self.batt.percent < self.charge_target_pct:
            self.align_pub.publish(Twist())
            self.sleep(0.5)
        self.charging = False
        gained = self.batt.energy_recovered_wh - recovered_before
        self.event("charge_finished", "info", f"{self.robot} charged to {self.batt.percent:.0f}% (+{gained:.2f} Wh)", gained)

    def undock(self) -> None:
        self.set_state(UNDOCKING)
        start, t_start = self.distance, self.now()
        travel = L.CHARGER_APPROACH - L.CHARGER_STANDOFF
        reverse = Twist()
        reverse.linear.x = -UNDOCK_SPEED
        while self.distance - start < travel:
            if self.now() - t_start > UNDOCK_TIMEOUT:
                self.align_pub.publish(Twist())
                raise TaskFailed("undock", f"moved only {self.distance - start:.2f} m backwards")
            self.align_pub.publish(reverse if not self.estop else Twist())
            self.sleep(0.1)
        self.align_pub.publish(Twist())
        self.event("undocked", "info", f"{self.robot} undocked")

    def leave_charger(self, cid: str) -> None:
        self.retreat_to_bay(UNDOCKING)
        self.release_resources([cid])
        self.set_state_force(IDLE)
        self.nav_status = "IDLE"
        self.goal, self.destination = None, ""

    def abandon_charger(self) -> None:
        """Dock or drive failed: get out of the charger pocket and try again later."""
        self.set_state_force(RECOVERING)
        try:
            self.retreat_to_bay(RECOVERING)
        except TaskFailed as e:
            self.event("recovery", "error", f"{self.robot} could not leave the charger: {e.detail}")
            self.healthy = False
            self.set_state_force(FAULTED)
            return
        chargers = [h for h in self.held if h in L.CHARGERS]
        if chargers:
            self.release_resources(chargers)
        self.set_state_force(IDLE)
        self.nav_status = "IDLE"

    # ================================================================== LiDAR docking
    def scan_view(self) -> Optional[D.ScanView]:
        msg = self.scan_msg
        if msg is None or self.now() - self.scan_time > SCAN_MAX_AGE:
            return None
        return D.ScanView(tuple(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)

    def run_dock(self, cfg: D.DockConfig) -> D.DockState:
        state = D.start(self.now())
        while state.phase not in (D.DOCKED, D.FAILED):
            if self.reset_flag:
                self.align_pub.publish(Twist())
                raise OrderAbort("reset")
            if self.estop:
                self.align_pub.publish(Twist())
                held_from = self.now()
                self.sleep(0.2)
                pause = self.now() - held_from
                state = replace(state, t_start=state.t_start + pause, last_seen=state.last_seen + pause)
                continue
            scan = self.scan_view()
            target = D.estimate_dock_target(scan, cfg.width) if scan is not None else None
            state, cmd = D.step(cfg, state, target, self.now())
            twist = Twist()
            twist.linear.x, twist.angular.z = cmd.linear, cmd.angular
            self.align_pub.publish(twist)
            time.sleep(0.1)
        self.align_pub.publish(Twist())
        return state

    def report_dock(self, target: str, state: D.DockState) -> bool:
        if state.phase == D.DOCKED:
            r = state.result
            self.event("dock_succeeded", "info", f"{self.robot} docked at {target}: pos_cm={r.position_error * 100.0:.1f} "
                       f"yaw_deg={math.degrees(r.yaw_error):.1f} time_s={r.duration:.1f} attempts={r.attempts}",
                       r.position_error)
            return True
        self.event("dock_failed", "error", f"{self.robot} failed to dock at {target}: {state.failure}")
        return False

    def dock_at_charger(self, cid: str) -> None:
        self.nav_status = "DOCKING"
        self.event("dock_started", "info", f"{self.robot} docking at {cid}")
        cfg = D.DockConfig(width=L.CHARGERS[cid].width, standoff=L.CHARGER_STANDOFF,
                           approach_distance=L.CHARGER_APPROACH - L.CHARGER_STANDOFF)
        state = self.run_dock(cfg)
        if not self.report_dock(cid, state):
            raise TaskFailed("dock", state.failure)

    def align_at_station(self, station: str, dx: float, dy: float, dyaw: float) -> None:
        """Dock on the front of the packing table with the LiDAR; odometric alignment is only the fallback."""
        self.event("dock_started", "info", f"{self.robot} docking at {station}")
        cfg = D.DockConfig(width=L.TABLE_WIDTH, standoff=L.STAND_OFF, approach_distance=STATION_DOCK_APPROACH,
                           fine_distance=STATION_DOCK_FINE, timeout=STATION_DOCK_TIMEOUT, max_retries=1)
        if not self.report_dock(station, self.run_dock(cfg)):
            self.fine_align(dx, dy, dyaw)
