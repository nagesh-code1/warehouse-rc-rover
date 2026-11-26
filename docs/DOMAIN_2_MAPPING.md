# Domain 2 mapping: official rules to implementation

**Status key**

| Status | Meaning |
|---|---|
| Live baseline | Worked in the 2026-11-01 live run of the old code |
| Logic tested | Pure-Python code exists and its unit tests ran; never run in Gazebo |
| Written | Code exists, but it has not been executed |
| **Missing** | Not found in the source when this file was written |

Snapshot taken on 2026-11-18 while parallel work was still in progress. Re-check any **Missing** row against the source
before relying on it. Nothing below has been run live since the upgrade (`docs/TEST_REPORT.md`).

## 2.1 Multi-Robot Order Fulfilment

*Scoring: orders completed per minute, late orders, collisions.*

| Requirement | Implementation | Status |
|---|---|---|
| Orders arrive at random times | `order_manager`: exponential inter-arrival times, adjustable rate | Live baseline |
| Three or more robots | `robot1` to `robot3`, each with its own Nav2 stack | Live baseline |
| Task allocation | `scheduler.py`, `task_allocator`: deadline, workload, congestion, failures, battery | Logic tested |
| Collect from shelves | `robot_agent`, `arm_controller`: alignment limit, sag correction | Written |
| Deliver to packing stations | Verified placement before an order counts as completed | Live baseline, unreliable there |
| Carry without losing the item | Rear cargo basket + contact load sensor; guarded descent; checked on pick and place | Tested in Gazebo (single robot, see TEST_REPORT) |
| Deadlocks at narrow aisles | `reservation.py`: atomic requests, aging, timeouts, wait-for graph | Logic tested, live baseline |
| Cross-aisle collisions | `routes.py`, seven reserved corridor cells, bays moved into pockets | Logic tested |
| Fewer wasted trips | Direct aisle-to-station routes instead of driving via the bay | Logic tested |
| Score: orders per minute, late orders | `metrics_node`, `scoring.py` | Written |
| Score: collisions | Chassis contact sensor in `sim_manager` | Live baseline |

## 2.2 Precision Docking and Charging Management

*Scoring: docking accuracy, tasks completed before battery depletion, idle time.*

| Requirement | Implementation | Status |
|---|---|---|
| Simulated battery drains over time | `battery.py`: power per activity, levels, time to empty and full | Logic tested |
| Battery connected to the robot | `robot_agent` integration | **Missing** |
| Charging station | `CHARGE_1` in `layout.py` | Logic tested |
| **Pallet station docking** (named in the rule) | No pallet station exists; `pallet_1` is only a static obstacle | **Missing** |
| LiDAR-based alignment | `docking.py`: finds the charger face in a scan and drives onto its centre line | Logic tested |
| Vision-based alignment | Optional in the rule; nothing consumes the camera image | Not built |
| Docking controller on the robot | ROS integration in `robot_agent` | **Missing** |
| Decide when to interrupt and recharge | `battery.py`: continue or interrupt decision | Logic tested |
| **Battery-aware behavior tree** (named as a key skill) | The behavior tree handles navigation only | **Missing** |
| Battery-aware scheduling | `scheduler.py`, `task_allocator` | Logic tested |
| Score: docking accuracy | `dock_succeeded` events feed `scoring.py` | Logic tested |
| Score: tasks before depletion | `battery_safe_tasks` | Logic tested |
| Score: idle time | `charging_idle_time_s`, per-robot `idle_time` | Logic tested |

## 2.3 Navigation Among Humans and Moving Obstacles

*Scoring: deliveries completed, minimum human distance violations, near misses.*

| Requirement | Implementation | Status |
|---|---|---|
| Simulated workers and forklifts | `actors.py` (logic) | Logic tested |
| Workers and forklift moving in Gazebo | `actor_driver` node | **Missing** |
| Dynamic obstacle tracking | `tracking.py` (logic) | Logic tested |
| Tracking from the robot's LiDAR | `obstacle_tracker` node | **Missing** |
| Safety zones and slowing near humans | `safety.py` (logic) | Logic tested |
| Speed limit applied to the wheels | `cmd_vel_gate` reading `/<robot>/safety` | **Missing** |
| Yielding at intersections | Corridor cells are reserved; workers are not part of reservations | Partial |
| Dynamic replanning | Nav2 replans at 1 Hz; `dynamic_replan` is counted | Written |
| Score: deliveries completed | `orders_completed` | Written |
| Score: minimum human distance violations | `human_violations`, `min_human_distance` | Logic tested |
| Score: near misses | Robot, worker and forklift counters | Logic tested |

## Known departures from the "no ground truth" rule

| Where | Use of simulator truth | Status |
|---|---|---|
| `robot_agent` | Subscribes to `/warehouse/ground_truth` for its own pose, fine alignment and AMCL re-seeding | Open |
| `arm_controller` | Reads robot and item poses from ground truth for grasp targets and verification | Open |
| `sim_manager` restocking | Puts items back on shelves with a pose command after delivery | Inventory reset, not a robot action |
| Dashboard Reset | Returns robots and items to their start poses | Operator reset only |

The first two rows conflict with the project's own rule and must be declared to judges if they are still open at demo
time.
