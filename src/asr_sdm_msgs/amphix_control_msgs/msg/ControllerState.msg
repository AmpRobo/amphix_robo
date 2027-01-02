# ControllerState.msg
# Internal state of the head-following controller. It is calculated, not measured.

std_msgs/Header header                 # frame of head_pose and body_points

geometry_msgs/Pose head_pose
geometry_msgs/Twist command            # linear.x [m/s], angular.y pitch and angular.z yaw rate [rad/s]

# yaw, pitch of every joint, from the head to the tail. Signs as in UnitCmd.
float64[] joint_positions              # [rad]
float64[] joint_velocities             # [rad/s]

geometry_msgs/Point[] body_points      # ends of the links, from the head to the tail [m]
