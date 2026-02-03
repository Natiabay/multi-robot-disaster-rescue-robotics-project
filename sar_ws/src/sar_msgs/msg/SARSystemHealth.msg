# One-glance health dashboard message.
builtin_interfaces/Time stamp
string system_state         # OK | STALLED | SLAM_FAILURE | COLLISION | SYSTEM_ERROR
string mission_state        # RUNNING | COMPLETE
bool slam_ok
bool nav2_ok
bool map_stalled
bool collision
bool vision_ok
bool exploration_enabled
int32 collision_count
float32 coverage_percent
float32 last_map_age_sec
float32 last_image_age_sec

