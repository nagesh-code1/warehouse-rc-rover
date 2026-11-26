# Test report

This report separates what was executed from what was not. **No live KPI exists for the upgraded system yet.**

## RC rover upgrade (2026-11-26): what ran in Gazebo

Environment: WSL Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15, headless, **one robot**, the real
`arm_controller` node. Scripts are in `scripts/rc_rover_gazebo/`. Verdicts come from the simulator's ground truth.

| Test | Result |
|---|---|
| `colcon build` (interfaces, common, description, manipulation, simulation) | OK |
| xacro → URDF → SDF; 4 wheel joints, 2+2 DiffDrive joints, basket contact collision names | OK |
| Skid-steer drive vs. ground truth (effective track 0.65 m) | straight 1.004, turns 0.985 / 1.029 / 1.014, arc 1.053 (true/odom). Run with the earlier basket position |
| Item in basket while driving: turns + 0.8 m/s stop | stayed within 8 mm. Run with the earlier basket position, **not re-run** after the basket moved 5 cm back |
| Unit tests (Windows, pytest) | 261 passed |

**Shelf → basket (pick)**, final code, last runs: item_04 PASS, item_08 PASS, item_01 **FAIL**. In the failed run the
item fell out of the grip on the way to the basket, and the load sensor correctly reported `ITEM_LOST`. Earlier runs
with the previous basket position: 5 of 6 PASS.

**Basket → packing table (place)**, final code: item_05 (cylinder) PASS, item_11 (cylinder) PASS, item_01 (box)
**FAIL**. The box reached the table but tipped onto its side at release. PASS means the item stands upright on the
table, a stricter check than the node's own verification, which accepted all three.

### Open problems (honest)

* **The item pivots and slides between the fingers** while the arm moves: up to 4 cm along the fingers and 2 cm
  down. This is a Gazebo/DART friction-grasp limitation (point contacts give almost no torsional friction). The
  code works around it with the guarded descent, the load-sensor re-grasp and the measured release height, but it
  is not fixed. Next steps: finger pads with compliant contact (`kp`/`kd`), or wider fingers.
* Fine alignment at the shelf and the robot pose used by the arm still come from the simulator (as before the
  upgrade).
### Full system run (2026-11-26, WSL, headless, 3 robots, `./run_warehouse.sh --headless`)

| | Original project (unchanged zip) | RC rover version |
|---|---|---|
| Startup (Gazebo, Nav2 ×3, AMCL, arms, agents, managers all ready) | OK | OK |
| Orders completed in the first ~8 min | **0** | **0** |
| Nav2 goals cancelled by the robot agent | 50 (shorter run) | 102 |
| Navigation FAILED after 4 recoveries | 9 | 24 |
| Collisions | 0 | 0 |

**Both versions stall in the same way**, so this is a bug that was already there, not caused by the RC rover. Nav2
plans and the controller starts driving, but the robot agent cancels the goal again and again ("forklift / worker
keeps blocking the path", "path blocked by track N"). robot1 and robot2 never leave their bays, and after 4 failed
recoveries the order is re-queued. Traffic reservations, deadlock prevention and the human yield behaviour are
working (seen in the event feed). The LiDARs are not blinded by the new car body (nearest return 0.46 m).

A run with `--no-actors` (no workers or forklift), meant to confirm the cause, never finished starting (ground truth
never arrived), so it is **inconclusive**.

**Root cause found (live data compared with the simulator's actor poses): a forklift livelock.** The forklift shuttles
along y = -5.45 m, the only corridor in front of the bays and stations. It yielded to any robot within 1.6 m inside a
±72° cone ahead of it, **including robot1 parked in its bay 1.15 m beside the lane**. So it stopped, turned back after
6 s, came back and stopped again, hovering at x ≈ -2.5 with its 1.8 m body (x -3.4 .. -1.6) in front of robot1's exit.
robot1's safety supervisor was in STOP for it (0.95 m) and never left; robot2 waited for the aisle robot1 held.

**Fixes (unit-tested, 272 tests pass):**

1. `actors.py`: an actor yields only for a robot **inside the corridor it is about to sweep** (lateral offset ≤ half
   width + robot radius + 0.15 m), not for a robot parked beside the lane. Tests reproduce the livelock (RED before
   the fix, GREEN after) and keep "stops for a robot crossing its lane".
2. `robot_agent.py` + `safety.hold_for_obstacle`: when the safety gate stops the robot for a person or forklift, the
   agent pauses its Nav2 goal and waits for the way to clear (at most 120 s per trip), instead of letting Nav2's
   progress checker abort and counting that as a navigation failure.

**Not yet verified live.** After fix 2 alone, a 10 min run still completed 0 orders: the livelock remained, and that
run is what exposed it. The run with both fixes never started properly (robot3's localisation was not ready after
300 s, so no orders were released), and it logged 3 robot3 / worker_2 contacts while robot3 was parked. Those are
unexplained and may be startup artefacts or a side effect of fix 1. **Next step: one clean full run** and check that
orders complete and collisions stay at 0.

**Live runs after the fixes (2026-11-26, `--no-camera`):**

* **Livelock fixed live:** robot1 and robot2 left their bays for the first time, drove the corridor and reached
  their shelves (x -1.0 / -3.3, y ≈ 1.9).
* **New problem, caused by the skid-steer base:** fine alignment at the shelf did not converge (heading errors 0.8 to
  2.8 rad), so the arm reported MISALIGNED. Fix written: `warehouse_common/align.py` (heading first, then straight
  depth correction, a few cm sideways left to the arm, minimum turn rate for skid steer; 8 tests incl. a simulated
  skid-steer base) plus a radial arm approach that tolerates 7 cm sideways (Gazebo pick re-test: PASS). **Not yet
  seen in a full run.**
* After fix 1 the forklift once brushed robot2 while robot2 was pulling out, so fix 3 was added: always yield to a
  MOVING robot ahead, ignore only robots standing still beside the lane. The last run still logged 2 robot2 /
  forklift contacts. Nominally a parked robot has 0.31 m clearance to the forklift lane; the cause is **not
  identified**.
* The machine (WSL, 8 cores) is overloaded with 3 robots: load average about 32, startup often exceeds 300 s, and the
  last run could not even answer pose queries. Runs on a stronger PC or with `--robots 2` are needed for a
  reliable full-system result.

**Final state for submission (20:05):** the forklift / worker changes (fixes 1 and 3) are **reverted to the original
behaviour**. In the live run they let the forklift brush past robots, and it tipped over. The original behaviour
never caused a collision, but it keeps the original corridor livelock. Kept: the RC rover, basket, arm, the agent's
obstacle hold and the skid-steer fine alignment. Unit tests: 274 passed.

## Pi Camera 3 + AprilTag detection (2026-11-26, Gazebo, one robot)

* Static test at the item_04 pick pose: the tag was detected in 110 of 111 frames. Estimated item centre
  (0.498, 0.012, 0.440) m against the true (0.510, 0.000, 0.442) m.
* 5-minute two-order take with the detector running (video `RC_rover_5min_vision.mp4`): both picks PASS. Both items
  reached the packing tables but **tipped onto their side** at release in this run; in the earlier takes most places
  ended upright.
* **The arm now picks from the camera** (wired in after the video): 4/4 vision-guided shelf grasps, camera error
  0.5–0.9 cm at 1280x720; item upright in the basket 2/4 (simulator-guided comparison 2/2). Details in
  docs/PI_CAMERA.md. The video above was recorded before this change, when the arm still used the simulator pose.
* Unit tests: 282 passed (8 in `test_vision.py`).

## 1. Status at a glance

| Question | Answer |
|---|---|
| Has the upgraded code been built with `colcon`? | **No** |
| Has it run in Gazebo with Nav2? | **No** |
| Has the demo (`./run_warehouse.sh --demo`) been run? | **No** |
| Has the long stress test been run? | **No** |
| Are the scoring numbers (orders/min, collisions, docking accuracy, human distance) measured? | **No: all unmeasured** |
| What was run? | Pure-Python unit tests and a kinematic fleet model on Windows (section 2) |

The development machine has no ROS 2 or Gazebo. Passing the tests below shows that the logic behaves as designed. It
does not show that the robots behave that way in simulation.

## 2. What was run offline (2026-11-18)

Environment: Windows 11, Python 3.11.9, pytest 9.1.1. No ROS, no physics.

### Unit tests

Final integrated code, 256 tests, all passing:

| Suite | Result | Covers |
|---|---|---|
| `src/warehouse_bringup/test` | 21 passed | demo timeline, evidence-only demo checklist, stress-test verdicts |
| `src/warehouse_common/test` | 235 passed | layout, IK, reservations, scheduler, orders, cross-aisle routes, battery, docking, scoring, tracking, safety, actors |

### Known gaps against the brief

* **Ground truth is still used** for the final alignment at shelves, as the fallback when station docking fails, and by
  `arm_controller.py` for the robot and item poses. Navigation and traffic decisions use AMCL.
* **AMCL has no automatic re-localisation any more**, because the old re-seeding read the simulator pose. The previous
  baseline saw AMCL get lost on this symmetric map, so a lost robot is a live risk.
* **No battery-aware behavior tree.** The charging decision is made in the robot agent; the official 2.2 text names
  behavior trees as a key skill.
* **The south corridor is one lane**, so a robot blocked by the forklift mostly waits instead of taking another route.
* **Nearest-station delivery:** a robot may deliver to a nearer free station than the one drawn for the order. The order
  record keeps the original station; the switch appears as a `station_reassigned` event.

Also checked: `py_compile` on the changed bringup Python, `bash -n` on every shell script, and the launcher's refusal of
`--demo` combined with `--robots` or `--no-actors`.

### Kinematic fleet model (`src/warehouse_common/test/fleet_sim.py`)

Three disc-shaped robots follow the real routes and obey the real `ReservationManager` at a constant 0.33 m/s for 30
simulated minutes, with a fixed 22 s pick and 16 s place. There are no workers, forklifts, batteries, Nav2, wheel slip
or grasp failures in this model.

| Seed | Direct routes (orders/min) | Via bay on every trip (orders/min) | Minimum centre distance |
|---|---|---|---|
| 1 | 0.93 | 0.80 | 1.15 m |
| 2 | 0.90 | 0.80 | 1.15 m |
| 3 | 0.97 | 0.77 | 1.15 m |

With delivery to the nearest free station (the default on the robots), eight seeds averaged **1.07 orders/min** at
0.33 m/s, with a worst seed of 0.97 and a minimum centre distance of 1.15 m.

Use these figures only to compare traffic strategies. **They are an upper bound for this model and are not a Gazebo
result.** Robots touch at 0.68 m, and the model recorded no wait-for cycle.

## 3. What has NOT been run

* `colcon build` of any package, including the changed interfaces
* Robot model conversion and world validation with `xacro` and `gz sdf` (`scripts/run_tests.sh` stages 3 and 4 need ROS)
* Gazebo physics: the carry rest, sag correction, grasp alignment and every pick or place
* Nav2 following the corridor waypoints, and early goal switching at those waypoints
* LiDAR docking against the simulated charger
* Workers, forklift, LiDAR tracking, safety zones and replanning
* The dashboard against a live backend
* Performance on an 8 GB VM

## 4. How to produce the real results (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic)

```bash
cd warehouse_project
chmod +x run_warehouse.sh demo.sh scripts/*.sh scripts/*.py
./scripts/install_deps.sh --yes                 # only if ROS 2, Gazebo or Nav2 are missing

source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
./scripts/run_tests.sh                          # offline tests, robot model, world and map

./run_warehouse.sh --demo --headless --no-camera
```

Open http://localhost:3000. The demo checklist is printed by `demo_director`:

```bash
grep demo_director log/latest_run/launch.log
```

For the long run, start the system in one terminal and the checker in another:

```bash
./run_warehouse.sh --headless --no-camera
python3 scripts/stress_test.py --minutes 30 --rate 2 --report docs/stress_report.md
python3 scripts/e2e_check.py --minutes 10 --report docs/e2e_report.md
```

`stress_test.py` exits with 0 only when every target was measured and met. Replace sections 1 to 3 of this report with
those results.

## 5. Previous baseline (2026-11-01, before this upgrade)

These results describe the **old** code. They were measured in a 2-core headless sandbox at 0.15 to 0.4x real time, with
ROS installed through conda.

| Area | Result |
|---|---|
| Unit tests | 37 of 37 passed |
| `colcon build`, dashboard build | Passed |
| Multi-robot Nav2 | Worked; AMCL occasionally lost track and was re-seeded |
| Dashboard controls, order generation, allocation, reservations | Passed in live checks |
| Pick and place, isolated rig | About 60 to 90 % depending on the batch |
| Pick and place, full 3-robot system | Not reliable |
| Live checks (`scripts/e2e_check.py`) | 18 passed, 3 failed, 2 not run |

KPI snapshot of that run (380 simulated seconds, about 23 wall minutes):

| KPI | Value |
|---|---|
| Orders created | 12 |
| Orders delivered | 2 |
| Late orders | 6 |
| Collisions | 9 |
| Near misses | 4 |
| Pickup failures | 4 |
| Delivery failures | 8 |
| Navigation failures | 5 |
| Recoveries | 20 |

Defects found in that run: robots touched in the open cross-aisle, the first grasp often closed on nothing, and held
items crept out of the fingers after about 100 to 200 simulated seconds. The upgrade targets these defects, but **whether
it fixes them is unproven until the live tests above have been run.** The full live table is in `docs/e2e_report.md`.
