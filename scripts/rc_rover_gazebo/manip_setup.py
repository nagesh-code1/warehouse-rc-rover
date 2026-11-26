"""Writes bridge.yaml (the project's own bridge entries) and prints the spawn poses as shell variables."""
import math
import sys

from warehouse_common import kinematics as K
from warehouse_common import layout as L
from warehouse_simulation import bridge_config as B

phase, item, station = sys.argv[1:4]
entries = B.robot_bridge_entries("robot1", use_camera=False)
entries.append(B._entry("/clock", f"/world/{L.WORLD_NAME}/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock",
                        "GZ_TO_ROS"))
# joint states straight to the namespaced topic (the full system throttles them through sim_relay)
for e in entries:
    if e["ros_topic_name"] == "/robot1/joint_states_raw":
        e["ros_topic_name"] = "/robot1/joint_states"
entries.append(B._entry(f"/items/{item}/gt_pose", f"/model/{item}/pose", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V",
                        "GZ_TO_ROS"))
B.write_yaml(entries, "bridge.yaml")
if phase == "pick":
    x, y, yaw = L.item_pick_pose(item)
else:
    x, y, yaw = L.station_drop_pose(station)
print(f"RX={x:.4f}\nRY={y:.4f}\nRYAW={yaw:.4f}")
bx, by, bz = K.BASKET_POINT
c, s = math.cos(yaw), math.sin(yaw)
print(f"IX={x + c * bx - s * by:.4f}\nIY={y + s * bx + c * by:.4f}\nIZ={bz + 0.005:.4f}")
print(f"IQZ={math.sin(yaw / 2):.5f}\nIQW={math.cos(yaw / 2):.5f}")
