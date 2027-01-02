# Trajectory time, published by traj_server at every command tick while a behavior planner sets the
# speed. It advances at `rate` seconds per second of wall time, so slowing down or stopping changes
# the timing of the trajectory but not its shape. The planner replans on this clock.

std_msgs/Header header                      # wall time of this tick
builtin_interfaces/Time trajectory_time     # same time line as Bspline.start_time
float64 rate                                # 0: stopped, 1: trajectory at its own speed
