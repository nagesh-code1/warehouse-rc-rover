#!/usr/bin/env python3
"""Drives the simulated workers and forklift with velocity commands (the physics engine moves them).

This node plays the people in the warehouse, so it may look at where the robots really are: a person sees a robot
and stops.  Nothing published here reaches a robot's decision making; robots only know actors through their LiDAR.
"""
import math
from typing import Dict, List, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from warehouse_common import actors as A
from warehouse_common import layout as L
from warehouse_robot_interfaces.msg import EntityPoses

COMMAND_PERIOD = 0.1          # s


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ActorDriver(Node):
    def __init__(self) -> None:
        super().__init__("actor_driver")
        self.seed = int(self.declare_parameter("seed", 7).value)
        self.randomness = float(self.declare_parameter("randomness", 1.0).value)
        self.demo = bool(self.declare_parameter("demo", False).value)
        self.enabled = bool(self.declare_parameter("enabled", True).value)
        self.poses: Dict[str, Tuple[float, float, float]] = {}
        self.robots: List[Tuple[float, float]] = []
        self.behaviours = self.make_behaviours()
        self.cmd_pubs = {n: self.create_publisher(Twist, f"/actors/{n}/cmd_vel", 10) for n in A.ACTORS}
        for name in A.ACTORS:
            self.create_subscription(TFMessage, f"/actors/{name}/gt_pose",
                                     lambda msg, n=name: self.on_pose(n, msg), 10)
        self.create_subscription(EntityPoses, "/warehouse/ground_truth", self.on_robots, 10)
        self.create_subscription(String, "/warehouse/reset", self.on_reset, 10)
        self.create_timer(COMMAND_PERIOD, self.tick)
        self.get_logger().info(f"actor_driver ready: {len(A.ACTORS)} actors, demo={self.demo}")

    def make_behaviours(self) -> Dict[str, A.ActorBehaviour]:
        randomness = 0.0 if self.demo else self.randomness
        return {name: A.ActorBehaviour(spec, self.seed, randomness, A.DEMO_SCRIPT.get(name, ()) if self.demo else ())
                for name, spec in A.ACTORS.items()}

    def on_pose(self, name: str, msg: TFMessage) -> None:
        if msg.transforms:
            tf = msg.transforms[0].transform
            self.poses[name] = (tf.translation.x, tf.translation.y, yaw_of(tf.rotation))

    def on_robots(self, msg: EntityPoses) -> None:
        self.robots = [(p.position.x, p.position.y) for n, p in zip(msg.names, msg.poses) if n in L.ROBOT_IDS]

    def on_reset(self, msg: String) -> None:
        if msg.data == "begin":
            self.behaviours = self.make_behaviours()

    def tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        for name, behaviour in self.behaviours.items():
            cmd = Twist()
            pose = self.poses.get(name)
            if self.enabled and pose is not None:
                result = behaviour.step(now, pose[0], pose[1], pose[2], self.robots)
                cmd.linear.x, cmd.linear.y, cmd.angular.z = result.vx, result.vy, result.wz
            self.cmd_pubs[name].publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ActorDriver()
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
