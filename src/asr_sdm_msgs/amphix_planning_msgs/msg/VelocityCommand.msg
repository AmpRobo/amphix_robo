# Speed and steering command from amphix_behavior_planner, one per planning cycle.
# Both are relative to the reference path: the speed along it, and a heading change away from
# or back toward it. Offsets and headings are in the path frame at the robot: tangent, left
# (horizontal, world up x tangent) and up (tangent x left). With steering disabled the steering
# fields stay zero / CENTER and the robot keeps to the path.

std_msgs/Header header

# header.stamp of the reference path the decision was made on; zero before the first path.
# Lets the consumer tell a decision about an older path from one about the current path.
builtin_interfaces/Time path_stamp

# Speed part of the action chosen for this cycle (Context-POMDP ACT_CUR / ACT_ACC / ACT_DEC).
uint8 ACTION_KEEP = 0
uint8 ACTION_ACCELERATE = 1
uint8 ACTION_DECELERATE = 2
uint8 action

# Steering part: yaw rate left / 0 / right times pitch rate up / 0 / down, relative to the path.
# CENTER keeps the current heading offset (and so follows the path when the offset is zero).
uint8 STEERING_CENTER = 0
uint8 STEERING_UP_LEFT = 1
uint8 STEERING_UP = 2
uint8 STEERING_UP_RIGHT = 3
uint8 STEERING_LEFT = 4
uint8 STEERING_RIGHT = 5
uint8 STEERING_DOWN_LEFT = 6
uint8 STEERING_DOWN = 7
uint8 STEERING_DOWN_RIGHT = 8
uint8 steering

float64 yaw_rate        # [rad/s] heading rate of the action relative to the path, + left
float64 pitch_rate      # [rad/s] + up (nose up; the planning_manager pitch is + down)

float64 lateral_offset          # [m] measured robot offset from the path, + left
float64 vertical_offset         # [m] + up
float64 yaw_offset              # [rad] measured heading offset from the path tangent, + left
float64 pitch_offset            # [rad] + up
float64 target_lateral_offset   # [m] predicted at the end of this control period
float64 target_vertical_offset  # [m]
float64 target_yaw_offset       # [rad]
float64 target_pitch_offset     # [rad]

# What decided the command.
uint8 MODE_POMDP = 0           # POMDP search, or braking when it is too late for one (value NaN)
uint8 MODE_EMERGENCY_STOP = 1  # an agent is already inside the collision zone
uint8 MODE_GOAL_REACHED = 2    # at the end of the path: brake to a stop
uint8 MODE_NO_PATH = 3         # no reference path received yet
uint8 MODE_OFF_PATH = 4        # robot too far from the reference path
uint8 MODE_NO_ODOMETRY = 5     # no recent odometry
uint8 mode

float64 target_speed    # [m/s] speed to reach by the end of this control period
float64 acceleration    # [m/s^2] signed acceleration of the action
float64 current_speed   # [m/s] measured speed. The decision is made from the speed expected when the
                        # command takes effect, target_speed - acceleration * control period.

float64 path_progress   # [m] robot arc length along the reference path
float64 path_length     # [m] length of the reference path
float64 lateral_error   # [m] distance from the robot to the reference path

uint32 num_agents       # agents in the POMDP state
float64 search_time     # [s] time spent in the search
float64 value           # search value estimate (NaN when no search ran)
