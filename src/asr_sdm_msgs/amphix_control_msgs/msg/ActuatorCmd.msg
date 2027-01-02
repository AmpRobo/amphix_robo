# ActuatorCmd.msg
# Command to the joints and screws of the robot.

std_msgs/Header header

UnitCmd[] units_cmd   # from the head to the tail, any number of units
