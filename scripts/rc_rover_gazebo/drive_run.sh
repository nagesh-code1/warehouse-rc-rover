#!/usr/bin/env bash
# headless gz server + robot1 + item in the basket + bridges, then run the drive test
source /opt/ros/jazzy/setup.bash
W="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
T=$HOME/rc_test; mkdir -p $T; cd $T
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; sleep 1
xacro $(cd "$W/../.." && pwd)/src/warehouse_description/urdf/mobile_manipulator.urdf.xacro robot_name:=robot1 use_camera:=false > r.urdf 2>/dev/null
gz sim -s -r $W/test_world.sdf > gz.log 2>&1 &
GZ=$!
until gz service -l 2>/dev/null | grep -q /world/warehouse/create; do sleep 1; done
ros2 run ros_gz_sim create -world warehouse -file r.urdf -name robot1 -x 0 -y 0 -z 0.02 > spawn.log 2>&1
sleep 3
ros2 run ros_gz_sim create -world warehouse -file $W/item.sdf -name item_t -x -0.18 -y 0 -z 0.27 >> spawn.log 2>&1
ros2 run ros_gz_bridge parameter_bridge \
  "/model/robot1/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist" \
  "/model/robot1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
  "/model/robot1/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" \
  "/model/item_t/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" \
  "/model/robot1/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" \
  "/model/robot1/arm/joint1/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double" \
  "/model/robot1/arm/joint2/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double" \
  "/model/robot1/arm/joint3/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double" \
  "/model/robot1/arm/joint4/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double" \
  "/world/warehouse/model/robot1/link/base_link/sensor/basket_contact/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts" \
  > bridge.log 2>&1 &
BR=$!
sleep 4
timeout 240 python3 $W/drive_test.py "$@"
kill $BR $GZ 2>/dev/null; sleep 1; pkill -f "gz sim" 2>/dev/null
tail -3 gz.log
