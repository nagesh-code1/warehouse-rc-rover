# Raspberry Pi Camera 3 + AprilTag detection

Every item carries an **AprilTag tag36h11** label: tag id N = `item_NN`. The black square is 4 cm wide, on a 5 cm white
label. The robot's **Raspberry Pi Camera Module 3** sits on a camera post at the front-left of the deck, 47 cm high and
turned 14° towards the centre line. The `tag_detector` node finds the tags and publishes each item's position in the
robot frame.

```
camera/image_raw + camera/camera_info  ->  tag_detector  ->  tag_detections (EntityPoses, base_link)
```

| Piece | File |
|---|---|
| Tag images (tag36h11 ids 1-12) | `scripts/make_apriltags.py` -> `src/warehouse_simulation/textures/` |
| Labels on the items in Gazebo | `world_builder._tag_label` (faces the aisle the robot picks from) |
| Pi Camera 3 in the robot model | `mobile_manipulator.urdf.xacro` (`camera_post_link`, `camera_link`; 66° HFOV, 640x480, 10 Hz) |
| Camera -> robot geometry | `warehouse_common/vision.py` (tests: `test_vision.py`) |
| Detector node | `warehouse_manipulation/tag_detector.py` (OpenCV aruco, `DICT_APRILTAG_36h11`) |

## Measured in Gazebo (2026-11-26)

The robot stood at the pick pose of item_04 and the detector ran for about 11 s: **110 of 111 frames** detected the
tag. The estimated item centre was (0.498, 0.012, 0.440) m against the true (0.510, 0.000, 0.442) m, an error of about
1–2 cm. The gripper tolerates ±4 cm in reach and ±7 cm sideways.

**Current limit:** the arm still takes the item position from the simulator, not from the detector. Wiring
`tag_detections` into `arm_controller.do_pick` is the next step: use the detection when it is fresh, and fail with
"item not seen" otherwise.

## On the real robot (Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-camera-ros python3-opencv
# Pi Camera 3 -> the topics the detector expects (robot namespace robot1)
ros2 run camera_ros camera_node --ros-args -r __ns:=/robot1 -r ~/image_raw:=camera/image_raw \
    -r ~/camera_info:=camera/camera_info -p width:=640 -p height:=480 -p format:=RGB888
ros2 run warehouse_manipulation tag_detector --ros-args -r __ns:=/robot1
ros2 topic echo /robot1/tag_detections
```

1. **Calibrate the camera once** (`ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 ...`) so
   `camera_info` has real intrinsics; pose accuracy depends on it.
2. **Print the labels** from `src/warehouse_simulation/textures/tag36h11_NN.png` at exactly 5 cm (black square 4 cm),
   and stick them on the side of each item that faces the aisle.
3. **Mount the camera** where `vision.CAMERA_XYZ / CAMERA_PITCH / CAMERA_YAW` say, or change those constants to match
   your mount.
4. A USB webcam works too: use `usb_cam` or `v4l2_camera` with the same remaps.
