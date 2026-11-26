#!/usr/bin/env bash
# Real-physics manipulation test in the real warehouse world (headless):
#   phase "pick" : robot1 spawned at the pick pose of ITEM -> pick_place(pick) -> item must end up in the basket
#   phase "place": robot1 spawned at the drop pose of STATION with ITEM lying in its basket -> pick_place(place)
# Usage: manip_run.sh pick|place ITEM STATION
W="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$W/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source $ROOT/install/setup.bash
PHASE=$1; ITEM=$2; STATION=$3
T=$HOME/rc_test/$PHASE; mkdir -p $T; cd $T
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; pkill -f arm_controller 2>/dev/null; sleep 1
WORLD=$ROOT/install/warehouse_simulation/share/warehouse_simulation/worlds/warehouse.sdf
xacro $ROOT/src/warehouse_description/urdf/mobile_manipulator.urdf.xacro robot_name:=robot1 \
  robot_color:="0.224 0.529 0.898 1" use_camera:=false > r.urdf 2>/dev/null
python3 $W/manip_setup.py $PHASE $ITEM $STATION > setup.env || exit 1
source setup.env
gz sim -s -r $WORLD > gz.log 2>&1 &
until gz service -l 2>/dev/null | grep -q /world/warehouse/create; do sleep 1; done
ros2 run ros_gz_sim create -world warehouse -file r.urdf -name robot1 -x $RX -y $RY -z 0.02 -Y $RYAW > spawn.log 2>&1
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=$T/bridge.yaml > bridge.log 2>&1 &
sleep 3
if [ "$PHASE" = place ]; then
  # lift the item out of the world shelf and set it into the basket pocket (test setup only)
  gz service -s /world/warehouse/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$ITEM\", position: {x: $IX, y: $IY, z: $IZ}, orientation: {x: 0, y: 0, z: $IQZ, w: $IQW}" >> spawn.log
fi
ros2 run warehouse_manipulation arm_controller --ros-args -r __ns:=/robot1 -p use_sim_time:=true > arm.log 2>&1 &
timeout 400 python3 $W/manip_test.py $PHASE $ITEM $STATION 2>&1 | tee out.txt; cp arm.log arm_last.log
echo "--- arm log (tail)"; grep -v "^\s*$" arm.log | tail -25
pkill -f arm_controller; pkill -f parameter_bridge; pkill -f "gz sim"; sleep 1
