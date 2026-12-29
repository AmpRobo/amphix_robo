# One way around agents on the reference path, see DetourRequest.

uint8 side                              # VelocityCommand.STEERING_*, seen along the path
float64 offset                          # [m] largest distance from the path without detours

# Rough shape, from the robot to where it is back on the path. A starting point for the
# optimization: it is not checked against the map beyond the corridor.
geometry_msgs/Point[] guide

# Spheres the robot's reference point has to stay out of: agent, robot body and safety margin. A
# moving agent has one for each place it takes while the robot passes.
geometry_msgs/Point[] keep_out
float64[] keep_out_radius               # [m] same size as keep_out
# When the agent has left the sphere for good, same size as keep_out. Zero: it stays there.
builtin_interfaces/Time[] keep_out_until
float64 keep_out_margin                 # [m] further away than the radius, where there is room
