# Ways around agents on the reference path, asked for by amphix_behavior_planner and planned, checked against the map and executed (or turned down) by the trajectory planner. A moving agent is
# gone around where the robot is going to meet it.
# Repeated every planning cycle until the reference path changes or the sides are closed
# (ReferenceCorridor.closed_sides).

std_msgs/Header header
builtin_interfaces/Time path_stamp      # header.stamp of the reference path it leaves and rejoins

# Best first. The first one that can be driven is taken: each of them is better than staying on the
# path, and asking for the next one only after a refusal would cost a planning cycle.
DetourOption[] options
