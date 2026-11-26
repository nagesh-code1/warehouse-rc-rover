builtin_interfaces/Time stamp
float64 sim_time
bool running
bool estop
uint32 orders_total
uint32 orders_completed
uint32 orders_pending
uint32 orders_processing
uint32 orders_late
uint32 orders_failed
float64 orders_per_minute
float64 avg_completion_time
uint32 collisions
uint32 near_misses
uint32 nav_failures
uint32 pickup_failures
uint32 delivery_failures
uint32 deadlock_preventions
uint32 recoveries
string[] robot_ids
float64[] utilization       # 0..1 fraction of time not IDLE
float64[] idle_time         # seconds
uint32[] tasks_completed
float64[] distance_travelled
float64[] avg_task_time
# ---- 2.1
float64 on_time_percent
uint32 reservation_conflicts
uint32 intersection_waits
uint32 alternative_routes
# ---- 2.2 (a value of -1 means "nothing measured yet")
uint32 docking_attempts
uint32 docking_successes
uint32 docking_failures
float64 docking_position_error_cm   # mean over successful docks
float64 docking_angle_error_deg
float64 docking_time_s
uint32 battery_safe_tasks
uint32 battery_depletions
uint32 tasks_interrupted
float64 charging_idle_time_s        # time robots spent charging or queued for a charger
float64 energy_used_wh
float64 energy_recovered_wh
# ---- 2.3 (a distance of -1 means "no such pair observed yet")
uint32 human_violations
uint32 forklift_violations
uint32 human_near_misses
uint32 forklift_near_misses
uint32 obstacle_waits
uint32 dynamic_replans
uint32 emergency_stops
float64 min_human_distance
float64 min_forklift_distance
float64 min_robot_distance
