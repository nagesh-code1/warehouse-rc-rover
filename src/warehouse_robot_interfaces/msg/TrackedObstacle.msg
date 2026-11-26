# A moving object tracked from the robot's own LiDAR (never from simulator ground truth).
uint32 track_id
string obstacle_type        # worker | forklift | unknown (estimated from the measured width)
float64 x                   # map frame
float64 y
float64 vx
float64 vy
float64 heading
float64 width
float64 confidence          # 0..1
float64 age_since_seen      # seconds since the last matching detection
