# Published by obstacle_tracker on /<robot>/safety; consumed by the cmd_vel gate and the robot agent.
builtin_interfaces/Time stamp
string robot_id
string zone                 # CLEAR | WARNING | CAUTION | STOP
float64 speed_scale         # 0..1
bool path_blocked           # a tracked obstacle is predicted to stay on the robot's way
string nearest_type         # "" | worker | forklift | unknown
float64 nearest_distance    # metres, -1 when nothing is tracked
float64 time_to_collision   # seconds, -1 when no collision is predicted
TrackedObstacle[] obstacles
