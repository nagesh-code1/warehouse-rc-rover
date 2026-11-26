# Metrics

Every value comes from simulation events or robot status. A value that has not been measured stays **-1** in
`MetricsSnapshot` and the dashboard shows a dash, so "nothing measured" can never look like a perfect score.

Aggregation code: `warehouse_common/scoring.py`. Published on `/warehouse/metrics`.

## Hackathon scoreboard

| Official rule | Scoreboard row | `MetricsSnapshot` field | Definition |
|---|---|---|---|
| 2.1 | Orders/min | `orders_per_minute` | Completed orders in the last 5 simulated minutes, per minute |
| 2.1 | Completed orders | `orders_completed` | Orders whose delivery passed verification |
| 2.1 | Late orders | `orders_late` | Finished after the deadline, or still open past it |
| 2.1 | Collisions | `collisions` | Chassis contact episodes, debounced per contact |
| 2.2 | Docking accuracy | `docking_position_error_cm` | Mean position error over successful docks |
| 2.2 | Battery-safe tasks | `battery_safe_tasks` | Orders delivered without the battery reaching CRITICAL |
| 2.2 | Charging idle time | `charging_idle_time_s` | Time on a charger or queued for one |
| 2.3 | Human violations | `human_violations` | `human_violation` events |
| 2.3 | Near misses | `near_misses` + `human_near_misses` + `forklift_near_misses` | Sum of the three near-miss counters |
| 2.3 | Minimum human distance | `min_human_distance` | Smallest robot-to-worker distance seen |

The 2.3 rule also scores deliveries completed, which is the Completed orders row.

## Other KPIs

| Group | Fields |
|---|---|
| Orders | `orders_total`, `orders_pending`, `orders_processing`, `orders_failed`, `avg_completion_time`, `on_time_percent` |
| Traffic | `deadlock_preventions`, `reservation_conflicts`, `intersection_waits`, `alternative_routes`, `recoveries` |
| Docking | `docking_attempts`, `docking_successes`, `docking_failures`, `docking_angle_error_deg`, `docking_time_s` |
| Energy | `energy_used_wh`, `energy_recovered_wh`, `battery_depletions`, `tasks_interrupted` |
| Safety | `forklift_violations`, `obstacle_waits`, `dynamic_replans`, `emergency_stops`, `min_forklift_distance`, `min_robot_distance` |
| Failures | `nav_failures`, `pickup_failures`, `delivery_failures` |
| Per robot | `utilization`, `idle_time`, `tasks_completed`, `distance_travelled`, `avg_task_time` |

## Events that feed the counters

| `WarehouseEvent.category` | Counter |
|---|---|
| `dock_started`, `dock_succeeded`, `dock_failed` | Docking attempts, successes, failures |
| `battery_safe_task`, `battery_depleted`, `task_interrupted` | Energy counters |
| `human_violation`, `forklift_violation` | Safety-distance violations |
| `near_miss_human`, `near_miss_forklift`, `near_miss` | Near misses |
| `obstacle_yield`, `dynamic_replan`, `intersection_wait` | Safety and traffic behaviour |
| `wait` (except expired requests) | Reservation conflicts |
| `recovery` with "switching to free station" or "swapped" | Alternative routes |
| `emergency_stop`, or `sim` with "EMERGENCY STOP engaged" | Emergency stops |

A `dock_succeeded` event carries `pos_cm=.. yaw_deg=.. time_s=..`. A success without valid values still counts as a
success but adds nothing to the accuracy average.

## Ground truth

Simulator positions may be used to **measure** the safety distances, because that is evaluation. They must not drive
robot decisions. `docs/DOMAIN_2_MAPPING.md` lists where the code still departs from this rule.

## Files

`~/warehouse_metrics/run_<timestamp>/` holds `metrics_timeseries.csv`, `orders.csv`, `events.csv` and `robots.csv`.

## Acceptance targets (`scripts/stress_test.py`)

| Target | Limit |
|---|---|
| Robot-robot, robot-human and robot-forklift collisions | 0 |
| All collisions | 0 |
| Near misses | At most 1 per 10 simulated minutes |
| Pick success | At least 95 % |
| Delivery success | At least 95 % |
| Throughput | At least 0.5 orders per simulated minute |
| Recharging | At least one charge that gains 5 % or more |
| Orders after charging | At least one order completed after the first recharge |
| Workload balance | Least busy robot does at least half the tasks of the busiest |

A target with no evidence is reported as NOT MEASURED and fails the run.
