#!/usr/bin/env python3
"""Demo director: plays the hackathon demo timeline and reports which demo steps really happened.

It acts only through the interfaces an operator has:
    /warehouse/submit_order_batch   orders
    /warehouse/set_order_rate       arrival rate
Workers and the forklift follow the scripted crossings of actor_driver (started with demo mode).
It never publishes KPIs or WarehouseEvents and never moves a robot, item or actor itself.

Its only output is the log, plus /warehouse/demo_status (std_msgs/String, JSON, latched) with the checklist.
"""
import json
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from warehouse_bringup import demo_steps as D
from warehouse_common import layout as L
from warehouse_robot_interfaces.msg import MetricsSnapshot, RobotStatus, WarehouseEvent
from warehouse_robot_interfaces.srv import SetRate, SubmitOrderBatch

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
RETRY_PERIOD = 3.0            # simulation seconds between attempts of a refused action
MAX_ATTEMPTS = 6


class DemoDirector(Node):
    def __init__(self) -> None:
        super().__init__("demo_director")
        self.declare_parameter("robots", ",".join(L.ROBOT_IDS))
        self.declare_parameter("report_after", 240.0)
        self.declare_parameter("low_battery_robot", "robot2")
        self.declare_parameter("initial_battery_percent", 32.0)
        self.robots = [r for r in self.get_parameter("robots").value.split(",") if r]
        self.report_after = float(self.get_parameter("report_after").value)

        self.running = False
        self.t0: Optional[float] = None
        self.next_action = 0
        self.attempts = 0
        self.retry_at = 0.0
        self.in_flight = False
        self.reported = False
        self.skipped = []
        self.checklist = D.DemoChecklist(robot_count=len(self.robots))

        self.cli_batch = self.create_client(SubmitOrderBatch, "/warehouse/submit_order_batch")
        self.cli_rate = self.create_client(SetRate, "/warehouse/set_order_rate")
        self.status_pub = self.create_publisher(String, "/warehouse/demo_status", LATCHED)
        self.create_subscription(Bool, "/warehouse/running", self.on_running, LATCHED)
        self.create_subscription(String, "/warehouse/reset", self.on_reset, 10)
        self.create_subscription(WarehouseEvent, "/warehouse/events", self.on_event, 200)
        self.create_subscription(MetricsSnapshot, "/warehouse/metrics", self.on_metrics, 10)
        for r in self.robots:
            self.create_subscription(RobotStatus, f"/{r}/status", self.on_status, 10)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(
            "DEMO MODE. Demo setting: %s starts at %.0f%% battery so that the charging story happens within minutes; "
            "everything else runs as in normal operation."
            % (self.get_parameter("low_battery_robot").value,
               float(self.get_parameter("initial_battery_percent").value)))

    def elapsed(self) -> float:
        now = self.get_clock().now().nanoseconds * 1e-9
        return 0.0 if self.t0 is None else now - self.t0

    # ------------------------------------------------------------------ observations
    def on_running(self, msg: Bool) -> None:
        self.running = msg.data

    def on_reset(self, msg: String) -> None:
        if msg.data == "done":
            self.t0 = None
            self.next_action = self.attempts = 0
            self.retry_at = 0.0
            self.in_flight = self.reported = False
            self.skipped = []
            self.checklist = D.DemoChecklist(robot_count=len(self.robots))
            self.get_logger().info("simulation was reset: restarting the demo timeline")

    def on_event(self, e: WarehouseEvent) -> None:
        self.checklist.on_event(self.elapsed(), e.category, e.robot_id, e.detail)

    def on_status(self, s: RobotStatus) -> None:
        zone = L.zone_at(s.x, s.y)
        aisle = L.ZONES[zone].aisle if zone else ""
        self.checklist.on_status(self.elapsed(), s.robot_id, s.state, s.order_id, s.battery, aisle,
                                 s.safety_zone, s.nearest_obstacle, s.charging)

    def on_metrics(self, m: MetricsSnapshot) -> None:
        self.checklist.on_metrics(self.elapsed(), m.orders_completed)

    # ------------------------------------------------------------------ timeline
    def advance(self, outcome: str) -> None:
        action = D.TIMELINE[self.next_action]
        self.get_logger().info(f"[demo t={self.elapsed():.0f}s] {action.label}: {outcome}")
        self.next_action += 1
        self.attempts = 0
        self.in_flight = False

    def retry_or_skip(self, why: str) -> None:
        self.in_flight = False
        self.attempts += 1
        self.retry_at = self.elapsed() + RETRY_PERIOD
        if self.attempts >= MAX_ATTEMPTS:
            self.skipped.append(f"{D.TIMELINE[self.next_action].label}: {why}")
            self.get_logger().warn(f"demo action skipped: {self.skipped[-1]}")
            self.advance("SKIPPED")

    def on_service_result(self, future) -> None:
        try:
            res = future.result()
        except Exception as e:                                   # noqa: BLE001
            self.retry_or_skip(f"service error {e!r}")
            return
        if res.success:
            self.advance("ok")
        else:
            self.retry_or_skip(res.message)

    def perform(self, action: D.DemoAction) -> None:
        if action.kind == D.ACTOR:
            self.advance("left to actor_driver, which plays the scripted crossings in demo mode")
            return
        client = self.cli_batch if action.kind == D.ORDERS else self.cli_rate
        if not client.service_is_ready():
            self.retry_or_skip(f"service {client.srv_name} is not available")
            return
        if action.kind == D.ORDERS:
            req = SubmitOrderBatch.Request()
            req.item_ids, req.station_id = list(action.payload[0]), action.payload[1]
        else:
            req = SetRate.Request()
            req.orders_per_minute = float(action.payload[0])
        self.in_flight = True
        client.call_async(req).add_done_callback(self.on_service_result)

    def tick(self) -> None:
        if not self.running:
            return
        if self.t0 is None:
            self.t0 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info("warehouse is running: demo timeline started")
        t = self.elapsed()
        if (self.next_action < len(D.TIMELINE) and not self.in_flight and t >= self.retry_at
                and t >= D.TIMELINE[self.next_action].at):
            self.perform(D.TIMELINE[self.next_action])
        status = self.checklist.as_dict()
        status.update(t=round(t, 1), skipped_actions=self.skipped,
                      low_battery_robot=self.get_parameter("low_battery_robot").value,
                      initial_battery_percent=float(self.get_parameter("initial_battery_percent").value))
        self.status_pub.publish(String(data=json.dumps(status)))
        if not self.reported and (self.checklist.complete or t >= self.report_after):
            self.reported = True
            self.print_report()

    def print_report(self) -> None:
        log = self.get_logger()
        log.info("=========== HACKATHON DEMO CHECKLIST ===========")
        for line in self.checklist.report_lines():
            log.info(line)
        for s in self.skipped:
            log.warn(f"skipped demo action: {s}")
        log.info("================================================")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DemoDirector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
