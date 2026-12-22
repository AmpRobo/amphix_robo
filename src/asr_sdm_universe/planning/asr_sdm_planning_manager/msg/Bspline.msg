int32 order
int64 traj_id
# On the trajectory clock (asr_sdm_planning_msgs/TrajectoryClock) when a behavior planner sets the
# speed, wall time otherwise.
builtin_interfaces/Time start_time
# header.stamp of the reference path this trajectory follows (/planning/reference_path); zero
# without a behavior planner.
builtin_interfaces/Time reference_stamp

float64[] knots
geometry_msgs/Point[] pos_pts

float64[] yaw_pts
float64 yaw_dt

# Heading of a nonholonomic robot follows the trajectory tangent, so pitch is
# planned together with the position instead of being derived downstream.
float64[] pitch_pts
float64 pitch_dt
