# Gazebo tests of the RC rover (headless, one robot)

Run inside Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic, after `colcon build` of the workspace:

    bash scripts/rc_rover_gazebo/drive_run.sh stow                 # skid-steer drive + item-in-basket test (flat test world)
    bash scripts/rc_rover_gazebo/manip_run.sh pick item_01 PK1     # real arm_controller: shelf -> basket
    bash scripts/rc_rover_gazebo/manip_run.sh place item_05 PK2    # real arm_controller: basket -> packing table
    bash scripts/rc_rover_gazebo/manip_suite.sh "pick:item_04:PK2 place:item_11:PK3"   # several runs, one verdict line each

The manipulation tests use the real warehouse world and judge the result from the simulator's ground truth:
PASS = the item stands upright in the basket (pick) or upright on the packing table (place).
Logs go to ~/rc_test/.
