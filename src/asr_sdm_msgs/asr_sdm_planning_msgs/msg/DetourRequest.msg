# A way around agents standing on the reference path, asked for by amphix_behavior_planner and
# planned, checked against the map and executed (or turned down) by the trajectory planner.
# Repeated every planning cycle until the reference path changes or the side is closed
# (ReferenceCorridor.closed_sides).

std_msgs/Header header
builtin_interfaces/Time path_stamp      # header.stamp of the reference path it leaves and rejoins

uint8 side                              # VelocityCommand.STEERING_*, seen along the path
float64 offset                          # [m] largest distance from the reference path

# Rough shape, from the robot to where it is back on the path. A starting point for the
# optimization: it is not checked against the map beyond the corridor.
geometry_msgs/Point[] guide

# Spheres the robot's reference point has to stay out of: agent, robot body and safety margin.
geometry_msgs/Point[] keep_out
float64[] keep_out_radius               # [m] same size as keep_out
float64 keep_out_margin                 # [m] further away than the radius, where there is room
