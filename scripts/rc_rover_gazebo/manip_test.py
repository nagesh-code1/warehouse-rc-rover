"""Drive the real arm_controller through one pick or place in Gazebo and judge the result from ground truth.
Also feeds /warehouse/ground_truth (what sim_manager does in the full system)."""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import JointState
from warehouse_common import kinematics as K
from warehouse_common import layout as L
from warehouse_robot_interfaces.action import PickPlace
from warehouse_robot_interfaces.msg import EntityPoses


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Test(Node):
    def __init__(self, item):
        super().__init__("manip_test", parameter_overrides=[])
        self.item = item
        self.poses = {}
        self.gt_pub = self.create_publisher(EntityPoses, "/warehouse/ground_truth", 10)
        self.create_subscription(TFMessage, "/robot1/gt_pose", lambda m: self.on_tf("robot1", m), 10)
        self.create_subscription(TFMessage, f"/items/{item}/gt_pose", lambda m: self.on_tf(item, m), 10)
        self.create_timer(0.1, self.publish_gt)
        self.cli = ActionClient(self, PickPlace, "/robot1/pick_place")
        self.feedback = []
        self.joints = {}
        self.create_subscription(JointState, "/robot1/joint_states", self.on_js, 10)

    def on_js(self, m):
        for a, b in zip(m.name, m.position):
            self.joints[a] = b

    def on_tf(self, name, m):
        for t in m.transforms:
            if name == "robot1" and not t.child_frame_id.endswith("robot1"):
                continue
            p = Pose()
            p.position.x, p.position.y, p.position.z = (t.transform.translation.x, t.transform.translation.y,
                                                        t.transform.translation.z)
            p.orientation = t.transform.rotation
            self.poses[name] = p
            return

    def publish_gt(self):
        m = EntityPoses()
        m.stamp = self.get_clock().now().to_msg()
        m.names = list(self.poses)
        m.poses = [self.poses[n] for n in m.names]
        self.gt_pub.publish(m)

    def item_in_base(self):
        r, i = self.poses["robot1"], self.poses[self.item]
        ry = yaw(r.orientation)
        dx, dy = i.position.x - r.position.x, i.position.y - r.position.y
        c, s = math.cos(-ry), math.sin(-ry)
        return (round(c * dx - s * dy, 3), round(s * dx + c * dy, 3), round(i.position.z, 3))


def main():
    phase, item, station = sys.argv[1:4]
    rclpy.init()
    n = Test(item)
    t0 = time.time()
    while ("robot1" not in n.poses or item not in n.poses) and time.time() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not n.cli.wait_for_server(timeout_sec=60):
        print("RESULT FAIL: pick_place server not up")
        return 1
    for _ in range(60):                    # let the arm initialise (it stows itself on start-up)
        rclpy.spin_once(n, timeout_sec=0.1)
    time.sleep(8.0)
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f"start: item in robot frame {n.item_in_base()}")
    g = PickPlace.Goal()
    g.mode, g.item_id, g.station_id = phase, item, station
    t_start = time.time()
    fut = n.cli.send_goal_async(g, feedback_callback=lambda f: n.feedback.append(f.feedback.phase))
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print("RESULT FAIL: goal rejected")
        return 1
    rf = gh.get_result_async()
    last, nfb = 0.0, 0
    while not rf.done() and time.time() - t_start < 330:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - last > 1.0 and item in n.poses:
            last = time.time()
            w = n.joints.get("finger_left_joint", 0) + n.joints.get("finger_right_joint", 0)
            q = [round(n.joints.get(f"arm_joint{i}", 0), 2) for i in range(1, 5)]
            ph = n.feedback[-1] if n.feedback else "-"
            print(f"  t={time.time() - t_start:5.1f} item {n.item_in_base()} w={w:.3f} q={q} [{ph[:28]}]")
    res = rf.result()
    for _ in range(30):
        rclpy.spin_once(n, timeout_sec=0.1)
    b = n.item_in_base()
    print(f"action: success={res.result.success} msg='{res.result.message}' width={res.result.gripper_width:.3f} "
          f"wall time {time.time() - t_start:.0f} s")
    print(f"end: item in robot frame {b}")
    if phase == "pick":
        lo, hi = K.BASKET_ITEM_X_RANGE
        upright_z = K.BASKET_FLOOR_Z + K.ITEM_HALF_HEIGHT
        in_basket = lo - 0.01 <= b[0] <= hi + 0.01 and abs(b[1]) < 0.02 and abs(b[2] - upright_z) < 0.006
        print("GROUND TRUTH:", "item is standing upright in the basket" if in_basket else
              "item is NOT upright in the basket")
        ok = res.result.success and in_basket
    else:
        i = n.poses[item].position
        st = L.STATIONS[station]
        on_table = (abs(i.x - st.x) <= L.TABLE_WIDTH / 2 and st.table_y0 <= i.y <= st.table_y1
                    and abs(i.z - L.ITEM_Z) < 0.006)          # standing upright on the table
        print(f"GROUND TRUTH: item at ({i.x:.3f},{i.y:.3f},{i.z:.3f}) ->",
              "on the packing table" if on_table else "NOT on the table")
        ok = res.result.success and on_table
    print("RESULT", "PASS" if ok else "FAIL")
    return 0 if ok else 2


sys.exit(main())
