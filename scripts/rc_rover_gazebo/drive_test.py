"""Measure how the 4WD skid-steer RC rover really moves (ground truth) vs. what odometry says, and whether an
item lying in the basket stays there while driving. Arg 'stow' holds the arm in the stow pose."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage

BASKET_TOPIC = "/world/warehouse/model/robot1/link/base_link/sensor/basket_contact/contact"


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class T(Node):
    def __init__(s):
        super().__init__("drive_test")
        s.gt = s.od = s.item = None
        s.imu_wz = 0.0
        s.basket = 0
        s.basket_names = set()
        s.pub = s.create_publisher(Twist, "/model/robot1/cmd_vel", 10)
        s.jp = [s.create_publisher(Float64, f"/model/robot1/arm/joint{i}/cmd_pos", 10) for i in range(1, 5)]
        s.create_subscription(TFMessage, "/model/robot1/pose", s.on_gt, 10)
        s.create_subscription(TFMessage, "/model/item_t/pose", s.on_item, 10)
        s.create_subscription(Odometry, "/model/robot1/odometry", s.on_od, 10)
        s.create_subscription(Imu, "/model/robot1/imu", lambda m: setattr(s, "imu_wz", m.angular_velocity.z), 10)
        s.create_subscription(Contacts, BASKET_TOPIC, s.on_bk, 10)

    def on_gt(s, m):
        for t in m.transforms:
            if t.child_frame_id.endswith("robot1"):
                tr = t.transform.translation
                s.gt = (tr.x, tr.y, yaw(t.transform.rotation), tr.z)

    def on_item(s, m):
        t = m.transforms[0].transform.translation
        s.item = (t.x, t.y, t.z)

    def on_od(s, m):
        p = m.pose.pose
        s.od = (p.position.x, p.position.y, yaw(p.orientation))

    def on_bk(s, m):
        s.basket += 1
        for c in m.contacts:
            s.basket_names.add(c.collision1.name + " | " + c.collision2.name)


def spin_for(n, sec, cmd=None):
    end = time.time() + sec
    while time.time() < end:
        if cmd is not None:
            n.pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.05)


def track_yaw(n, sec, cmd):
    end = time.time() + sec
    gs = os_ = 0.0
    lg, lo = n.gt[2], n.od[2]
    t0 = time.time()
    while time.time() < end:
        n.pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.05)
        gs += (n.gt[2] - lg + math.pi) % (2 * math.pi) - math.pi
        lg = n.gt[2]
        os_ += (n.od[2] - lo + math.pi) % (2 * math.pi) - math.pi
        lo = n.od[2]
    return gs, os_, time.time() - t0


def item_in_base(n):
    gx, gy, gyaw, _ = n.gt
    ix, iy, iz = n.item
    c, s_ = math.cos(-gyaw), math.sin(-gyaw)
    dx, dy = ix - gx, iy - gy
    return (round(c * dx - s_ * dy, 3), round(s_ * dx + c * dy, 3), round(iz, 3))


def main():
    rclpy.init()
    n = T()
    t0 = time.time()
    while (n.gt is None or n.od is None or n.item is None) and time.time() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.gt is None or n.od is None or n.item is None:
        print("NO DATA gt", n.gt, "od", n.od, "item", n.item)
        return 1
    if "stow" in sys.argv:
        for p, v in zip(n.jp, (0.0, -1.3, 2.85, -0.30)):
            p.publish(Float64(data=v))
    spin_for(n, 3.0, Twist())
    print(f"settled: base z {n.gt[3]:.3f}  item in base frame {item_in_base(n)}  basket contact msgs {n.basket}")
    print("  contacts:", sorted(n.basket_names)[:4])
    g0, o0 = n.gt, n.od
    c = Twist()
    c.linear.x = 0.4
    spin_for(n, 5.0, c)
    spin_for(n, 1.5, Twist())
    gd = math.hypot(n.gt[0] - g0[0], n.gt[1] - g0[1])
    od = math.hypot(n.od[0] - o0[0], n.od[1] - o0[1])
    print(f"straight 0.4 m/s 5 s: true {gd:.3f} m, odom {od:.3f} m, true/odom {gd / od:.3f}, "
          f"heading drift {math.degrees(n.gt[2] - g0[2]):.2f} deg   item {item_in_base(n)}")
    ratios = {}
    for w in (0.4, 1.0, 1.6):
        c = Twist()
        c.angular.z = w
        spin_for(n, 1.0, c)
        gs, os_, dt = track_yaw(n, 4.0, c)
        imu = n.imu_wz
        spin_for(n, 1.5, Twist())
        ratios[w] = round(gs / os_, 3)
        print(f"rotate cmd {w:.1f}: true {gs / dt:.3f} rad/s, odom {os_ / dt:.3f}, imu {imu:.3f}, "
              f"true/odom {gs / os_:.3f}   item {item_in_base(n)}")
    c = Twist()
    c.linear.x, c.angular.z = 0.3, 0.5
    gs, os_, dt = track_yaw(n, 5.0, c)
    spin_for(n, 1.5, Twist())
    print(f"arc 0.3/0.5: yaw true {gs:.3f} odom {os_:.3f} ratio {gs / os_:.3f}")
    c = Twist()
    c.linear.x = 0.8
    spin_for(n, 3.0, c)
    spin_for(n, 2.0, Twist())
    b = item_in_base(n)
    print(f"after 0.8 m/s + brake: item {b}  basket msgs {n.basket}")
    ok = -0.215 <= b[0] <= -0.145 and abs(b[1]) < 0.03 and 0.22 < b[2] < 0.30
    print("ITEM_STAYED_IN_BASKET" if ok else "ITEM_LEFT_BASKET")
    print("RATIOS", ratios)
    return 0


sys.exit(main())
