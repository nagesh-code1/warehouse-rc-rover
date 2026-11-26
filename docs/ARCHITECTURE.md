# Architecture

ROS 2 Jazzy, Gazebo Harmonic and Nav2. Geometry lives in one place (`warehouse_common/layout.py`). Decision logic lives
in pure-Python modules that can be tested without ROS, and each ROS node is a thin wrapper around them.

```
                     React dashboard  <-- WebSocket / REST -->  dashboard_bridge
                                                                      ^
            orders          assignments                               | status, events, metrics
 order_manager --> task_allocator --> robot_agent (x3) ----------> metrics_node
       ^                                |    |    |
       | order updates                  |    |    +--> /traffic/request --> traffic_manager
       +--------------------------------+    |                              (aisles, corridor, stations)
                                             |
                  NavigateToPose <-----------+-----------> pick_place (arm_controller x3)
                        |
                     Nav2 (x3) --> cmd_vel_nav --> cmd_vel_gate --> cmd_vel --> Gazebo
                                                       ^
                 LiDAR --> obstacle_tracker (x3) ------+ /<robot>/safety (zone, speed scale)

 demo_director (demo only) --> orders, order rate, actor route requests
 actor_driver --> workers and forklift in Gazebo
 sim_manager --> ground truth for evaluation, collision monitor, pause / reset / e-stop
```

## Packages

| Package | Responsibility |
|---|---|
| `warehouse_robot_interfaces` | Messages, services and the pick-and-place action |
| `warehouse_common` | Pure-Python core: layout, kinematics, reservations, routes, scheduler, battery, docking, scoring |
| `warehouse_description` | RC rover model (4WD skid steer, arm mast, cargo basket + load sensor, IMU) |
| `warehouse_simulation` | World generator, bridges, `sim_manager`, actors |
| `warehouse_navigation` | Nav2 configuration, `cmd_vel_gate`, obstacle tracking |
| `warehouse_manipulation` | `arm_controller` pick-and-place action server |
| `warehouse_robot_agent` | Per-robot state machine |
| `warehouse_order_manager` | Order generation and the authoritative order book |
| `warehouse_task_allocator` | Assigns orders to robots |
| `warehouse_traffic_manager` | Reservations, queues, stall and fault recovery |
| `warehouse_metrics` | KPIs and CSV export |
| `warehouse_dashboard_bridge` | FastAPI and WebSocket backend |
| `warehouse_bringup` | Launch, start-up sequencing, demo director |

## Traffic model

The south cross-aisle is a **corridor of seven reserved cells** (`XS0` to `XS6`) with side pockets. Pockets are the
aisles, the station drop poses, the charger and each robot's private bay. Robots stop only in pockets.

1. A robot reserves every cell between two pockets, plus the destination, in one atomic request.
2. It drives along the lane centre (`routes.waypoints`) and releases cells behind it.
3. A robot that owns cells already owns its destination, so it never waits inside the corridor.

Deadlock argument:

* Ordinary requests are all-or-nothing, so there is no hold-and-wait.
* A robot in a pocket may queue for corridor cells to **evacuate** that pocket. This cannot close a cycle, because cell
  owners never wait.
* Evacuations are served first, since a robot queued for that pocket depends on them.
* `try_only` requests never join the queue, so they add no wait-for edge.
* A robot's private bay can never be occupied by another robot, so a retreat always has a destination.

## Pick and place

| Defect in the baseline | Change |
|---|---|
| Fingers could hit and push the item | The base must be within 2.5 cm sideways of the item before the arm moves |
| Extended arm sagged below its command | Encoder reading at pre-grasp corrects the target, limited to 3 cm |
| Held item crept out of the fingers | The rover drives with an empty hand: the item rides in the rear basket, a load sensor confirms it |

Grasping remains contact physics. Nothing is attached or teleported to the gripper.

## Decision modules

| Module | Purpose |
|---|---|
| `battery.py` | Immutable battery model, levels, energy needed per task, continue or interrupt decision |
| `docking.py` | Finds the charger face in a LiDAR scan and drives ALIGN, APPROACH, FINE, VERIFY, DOCKED, with back-out and retry |
| `scoring.py` | Turns events and status into scoreboard values; unmeasured stays -1 |
| `routes.py` | Corridor cells and waypoints |
| `reservation.py` | Atomic reservations, evacuation priority, aging, timeouts, wait-for graph |

## Status

This document describes the intended design. `docs/DOMAIN_2_MAPPING.md` records which parts exist in the source, and
`docs/TEST_REPORT.md` records what has been run.
