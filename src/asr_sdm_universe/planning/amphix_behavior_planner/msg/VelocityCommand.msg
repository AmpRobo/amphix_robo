# Longitudinal speed command from amphix_behavior_planner, one per planning cycle.
# The robot keeps following its reference path; only the speed along it is commanded.

std_msgs/Header header

# Action chosen for this cycle (Context-POMDP ACT_CUR / ACT_ACC / ACT_DEC).
uint8 ACTION_KEEP = 0
uint8 ACTION_ACCELERATE = 1
uint8 ACTION_DECELERATE = 2
uint8 action

# What decided the command.
uint8 MODE_POMDP = 0           # POMDP search
uint8 MODE_EMERGENCY_STOP = 1  # an agent is already inside the collision zone
uint8 MODE_GOAL_REACHED = 2    # at the end of the path: brake to a stop
uint8 MODE_NO_PATH = 3         # no reference path received yet
uint8 MODE_OFF_PATH = 4        # robot too far from the reference path
uint8 MODE_NO_ODOMETRY = 5     # no recent odometry
uint8 mode

float64 target_speed    # [m/s] speed to reach by the end of this control period
float64 acceleration    # [m/s^2] signed acceleration of the action
float64 current_speed   # [m/s] measured speed the decision was made from

float64 path_progress   # [m] robot arc length along the reference path
float64 path_length     # [m] length of the reference path
float64 lateral_error   # [m] distance from the robot to the reference path

uint32 num_agents       # agents in the POMDP state
float64 search_time     # [s] time spent in the search
float64 value           # search value estimate (NaN when no search ran)
