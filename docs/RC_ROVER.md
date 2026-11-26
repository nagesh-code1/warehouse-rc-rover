# RC rover mobile manipulator (4WD skid steer + mast arm + cargo basket)

Each robot is now a 4-wheel-drive RC rover. The 4-DOF arm sits on a mast above the car, and a cargo basket rides
on the rear deck. The rover drives with an **empty hand**. The picked item rides loose in the basket and is
taken out again at the packing station. Everything is real Gazebo physics: no attach or detach joints, no
teleporting, no frictionless casters.

Model: [`src/warehouse_description/urdf/mobile_manipulator.urdf.xacro`](../src/warehouse_description/urdf/mobile_manipulator.urdf.xacro).
Arm logic: [`arm_controller.py`](../src/warehouse_manipulation/warehouse_manipulation/arm_controller.py).
Geometry and IK: [`kinematics.py`](../src/warehouse_common/warehouse_common/kinematics.py).

## 1. Hardware

| Part | Design |
|---|---|
| Chassis | 0.50 × 0.30 m tub, deck at 0.20 m, RC body shell with skirts, hood, wheel arches, bumpers, head and tail lights. The collision box is 0.50 × 0.45 m (it covers the tyres), so the 0.34 m robot radius used by Nav2, safety and traffic is unchanged |
| Drive | 4 driven wheels, r = 0.075 m, wheelbase 0.33 m, track 0.39 m. Skid steering through `gz-sim-diff-drive-system`, with 2 joints per side |
| Sensors | front and rear 2D LiDAR in the bumpers, **Raspberry Pi Camera 3 on a camera post with AprilTag detection** ([PI_CAMERA.md](PI_CAMERA.md)), **IMU** (new, `/robotN/imu`), chassis contact sensor (collisions), **basket load sensor** (new, `/robotN/basket_contact`) |
| Arm | the same 4-DOF arm and 2-finger gripper, now on a 0.10 m mast, shoulder at z = 0.40 m. The turret turns ±3.2 rad (shelf in front, basket behind). The wrist range is ±2.5 rad. Joints are **PID** servos: an integral term clamped by `i_max` removes gravity sag |
| Basket | 0.12 × 0.23 m on the rear deck (centre x = −0.18 m, floor at z = 0.21 m). Three 7 cm walls, guide rails that hold the item with 8 mm play sideways, and a low 12 mm front lip. A loose item can slide between the back wall and the lip (item centre −0.21 to −0.15 m), and across that whole range every arm joint stays at least 0.2 rad from its limit |

### Why skid steer and not Ackermann steering

The warehouse aisles are 1.6 m wide single lanes, and the robot has to face a shelf to pick. A steered RC car
needs a turning circle, so it cannot turn round or face a shelf in an aisle. Real warehouse and field rovers
(Clearpath Husky and Jackal, most 4WD RC robot kits) are skid-steer for exactly this reason. The rover keeps
in-place turns, so Nav2, the traffic manager and the docking logic work unchanged.

### Skid-steer calibration (measured in Gazebo)

A skid-steer rover turns slower than the geometric track predicts, because the tyres scrub sideways. This was
measured headless in Gazebo Harmonic, with ground truth compared against wheel odometry:

| Test | Geometric track 0.39 m: true/odom | Effective track 0.65 m: true/odom |
|---|---|---|
| straight 0.4 m/s, 5 s | 1.004 (2.009 m true vs 2.002 m odom) | 1.004 |
| turn in place 0.4 rad/s | 0.577 | 0.985 |
| turn in place 1.0 rad/s | 0.606 | 1.029 |
| turn in place 1.6 rad/s | 0.596 | 1.014 |
| arc 0.3 m/s, 0.5 rad/s | 0.632 | 1.053 |

`skid_track = 0.65` (0.39 / 0.60) is set as the DiffDrive `wheel_separation`. Commanded and odometric yaw rates
then match the real yaw rate within ±5%. Heading drift on a 2 m straight run is 0.9°. The IMU yaw rate agrees with
ground truth to within the sensor noise.

The same run checked the basket: an item standing in the pocket stayed within 8 mm of the pocket centre through all
the turns and a full-speed (0.8 m/s) stop.

## 2. Pick and place sequence

**pick** (at the shelf): raise the arm → pre-grasp → straight-line approach → close the gripper → check the finger
gap → lift → retract → **tuck** (arm almost upright) → **turret swing 180°** (only q1 moves, so the arm and the
item stay inside the 0.34 m robot radius) → straight down over the basket → **guarded descent**: 5 mm steps, stop
as soon as the load sensor feels the item touch the basket floor → open → **straight up** out of the basket →
swing back → stow. Success needs the load sensor to report the item and the hand to be open.

**place** (at the packing station): check the load sensor → **locate the item** from the load sensor's contact
points (a tactile floor) → swing to the basket → open hand straight down over the item → close → check the finger
gap → **measure where the item sits in the grip** (it is standing on the basket floor at that moment) → straight up
(the load sensor must go empty) → swing to the front → safe pose → approach → lower in 3 mm steps to 6 mm above the
table, stopping early on contact (arm tracking error or finger-gap change) → release → retract → stow. The referee check uses the simulator pose: the item must be on the
table, the basket empty and the gripper open.

Lessons from the Gazebo runs, all now fixed in the code:

* Without an integral term the folded arm hung about 3 cm low over the basket, and the item landed on the pocket
  edge. Fix: PID servos.
* A sag correction measured while the arm was still settling pushed the item onto the back stop, and it tipped over.
  Fix: no sag correction on the basket side, and the guarded descent instead.
* A joint-space move out of or into the basket swung the fingers through the item, or flung the item out behind
  the car. Fix: every move near the basket is a straight Cartesian line.
* Braking slides the item along the basket, and the palm then landed on it during the re-grasp. Fix: locate the
  item with the load sensor's contact points.
* Close to the mast, the elbow reached its limit while lifting and the item squeezed out. Fix: the basket moved
  5 cm back.
* The tracking-error contact signal came too late at the table, because the item tilts in the grip instead of
  stalling the arm. Fix: release height taken from the in-grip offset measured in the basket.

## 3. Results

See [TEST_REPORT.md](TEST_REPORT.md), section "RC rover".
