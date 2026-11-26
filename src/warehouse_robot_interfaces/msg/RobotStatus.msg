builtin_interfaces/Time stamp
string robot_id
string state                # IDLE ASSIGNED NAVIGATING_TO_SHELF WAITING_FOR_AISLE POSITIONING_FOR_PICKUP ... CHARGING
string order_id
string item_id
string nav_status           # IDLE | NAVIGATING | SUCCEEDED | FAILED | RECOVERING
string arm_status           # STOWED | MOVING | PICKING | PLACING | HOLDING | FAULT
string gripper_status       # OPEN | HOLDING | EMPTY_CLOSED | UNKNOWN
string destination
bool has_goal
float64 goal_x
float64 goal_y
float64 goal_yaw
float64 x
float64 y
float64 yaw
float64 speed
float64 battery             # state of charge, percent (warehouse_common.battery)
float64 distance_travelled
uint32 tasks_completed
uint32 tasks_failed
uint32 queue_length
string[] queued_orders
string[] held_resources
string waiting_for
bool healthy
float32[] path_xy           # flattened (x0,y0,x1,y1,...) global plan, sub-sampled
# ---- energy
string battery_level        # NORMAL | LOW | URGENT | CRITICAL | DEPLETED
float64 battery_capacity_wh
float64 power_w             # present draw (negative while charging)
float64 time_to_empty_s
float64 time_to_full_s
float64 energy_used_wh
float64 energy_recovered_wh
bool charging
string charger_id
uint32 battery_safe_tasks   # orders delivered without the battery reaching CRITICAL
# ---- safety (from the robot's own sensors)
string safety_zone          # CLEAR | WARNING | CAUTION | STOP
string nearest_obstacle     # "" | worker | forklift | unknown
float64 nearest_obstacle_distance
float64 speed_scale         # 0..1 applied by the cmd_vel gate
float64 eta_s               # estimated seconds to finish the active order, 0 when idle
