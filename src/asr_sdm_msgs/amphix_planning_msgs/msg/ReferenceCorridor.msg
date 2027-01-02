# Free space beside the reference path, from the trajectory planner's map. Offsets are in the path
# frame: left (horizontal, world up x tangent) and up (tangent x left).

std_msgs/Header header
builtin_interfaces/Time path_stamp      # header.stamp of the reference path it belongs to

# Sample i is at arc length start + i * spacing. Past the last sample the map is not known yet.
float64 start                           # [m]
float64 spacing                         # [m]
float32[] left                          # [m] how far the path can be moved to each side, >= 0
float32[] right
float32[] up
float32[] down

# Where the path without detours around agents is from there [m], to the left and up. Zero unless the
# reference path is on such a detour.
float32[] nominal_left
float32[] nominal_up

# Bit VelocityCommand.STEERING_* is set while a detour to that side stays turned down.
uint16 closed_sides
