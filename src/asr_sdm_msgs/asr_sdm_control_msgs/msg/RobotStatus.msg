# RobotStatus.msg
# State of the whole robot. The pose is in nav_msgs/Odometry, the battery in
# sensor_msgs/BatteryState and the joint angles for TF in sensor_msgs/JointState.

uint8 MODE_IDLE = 0
uint8 MODE_RUNNING = 1
uint8 MODE_HOMING = 2
uint8 MODE_ESTOP = 3

std_msgs/Header header

uint8 mode            # one of MODE_*
uint32 error_flags    # 0: no error
string message        # description of the error, empty if there is none

UnitStatus[] units    # from the head to the tail, any number of units
