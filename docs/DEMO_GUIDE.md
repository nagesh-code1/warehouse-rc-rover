# Hackathon demo guide

> **Not rehearsed yet.** The demo has not been run in Gazebo. Run it at least twice on the judging machine first, and
> time it there. Timings below are the script, not a measurement.

## Start

```bash
chmod +x run_warehouse.sh demo.sh scripts/*.sh scripts/*.py   # once, after unpacking
./run_warehouse.sh --demo                                     # Gazebo window + dashboard
./run_warehouse.sh --demo --headless --no-camera              # for a slow VM
```

Wait for `Dashboard: http://localhost:3000`, then open it. The timeline starts when the warehouse reports RUNNING.
Stop with **Ctrl+C**.

## What the director does

`demo_director` only makes requests that an operator could make. Simulated seconds are counted from RUNNING.

| Time | Request | Interface |
|---|---|---|
| 0 to 2 s | Orders into aisles A0, A2 and A3 | `/warehouse/submit_order_batch` |
| 25 s | `worker_1` walks across the corridor at x = 1.25 | `/warehouse/actor_script` |
| 50 s | `forklift_1` stops in the corridor at x = 0 for 20 s | `/warehouse/actor_script` |
| 70 to 71 s | Second wave of orders | `/warehouse/submit_order_batch` |
| 90 s | Random orders continue at 2 per minute | `/warehouse/set_order_rate` |

**The one demo setting:** `robot2` starts at 32 % battery instead of 100 %, through the `initial_battery_percent`
parameter of `robot_agent`. Tell the judges this. Without it, a working robot needs roughly 12 to 15 simulated minutes
to reach the urgent level. Change it with `demo_low_battery_robot:=` and `demo_initial_battery:=` on the launch command.

The director never publishes KPIs or events and never moves a robot, item or actor. The charging part follows from the
real battery, so the whole story may take longer than the 1 to 2 minutes the scripted requests occupy.

## The 16 checked steps

A step passes only when the running system shows evidence for it.

| # | Step | Evidence |
|---|---|---|
| 1 | Multiple orders arrive | `order_created` events |
| 2 | 3 robots receive different tasks | Three different order ids in robot status |
| 3 | Robots enter different aisles | Two robots inside different aisles at once |
| 4 | Traffic coordination occurs | `wait` or `deadlock_prevented` event |
| 5 | Worker crosses a robot's path | Robot sensors report a worker in a safety zone |
| 6 | Robot slows or stops | CAUTION or STOP zone after step 5 |
| 7 | Robot resumes | Zone returns to CLEAR |
| 8 | Forklift blocks another path | Robot sensors report a forklift in CAUTION or STOP |
| 9 | Robot replans | `dynamic_replan` event after step 8 |
| 10 | One robot reaches low battery | Battery below 30 % |
| 11 | Robot requests charging | Charger request event, or the robot is on a charger |
| 12 | Robot docks | `dock_succeeded` event, or robot status says charging |
| 13 | Battery increases | Battery rises by at least 1 % after docking |
| 14 | Robot returns to the fleet | The robot has a new order after charging |
| 15 | Orders continue | `order_completed` after docking |
| 16 | Dashboard KPIs are published | `/warehouse/metrics` reports a completed order |

The checklist prints when all 16 steps are seen, after 240 simulated seconds, and on shutdown:

```bash
grep demo_director log/latest_run/launch.log
```

A step that did not happen is shown as `[ -- ] not observed`. Report that honestly rather than rerunning until the list
looks clean.

## Suggested talk track

1. **Orders:** show three orders arriving and three robots taking different work.
2. **Traffic:** point at the coloured corridor cells and aisle zones on the map.
3. **Humans:** when the worker crosses, show the robot card change from CLEAR to CAUTION or STOP, then back.
4. **Forklift:** show the robot yielding, then the replan event in the feed.
5. **Charging:** follow robot2 from low battery through docking to the rising battery bar.
6. **Scoreboard:** finish on the live numbers, and mention that an unmeasured value shows a dash.

## If something goes wrong

| Symptom | Action |
|---|---|
| `demo action skipped: nothing subscribes to /warehouse/actor_script` | `actor_driver` is not running: check `log/latest_run/launch.log` |
| Real-time factor is low | Add `--headless --no-camera` |
| A robot faults | Leave it running: recovery and re-queued orders are part of the system |
| You need a clean restart | Press **Reset** on the dashboard: the director restarts its timeline |
