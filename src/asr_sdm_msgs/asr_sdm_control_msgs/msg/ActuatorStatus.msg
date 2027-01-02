# ActuatorStatus.msg
# State of one joint axis or one screw. Quantities that are not measured are NaN.

string name           # joint name in the URDF
float64 position      # [rad] in the direction of the URDF joint
float64 velocity      # [rad/s]
float64 effort        # [Nm]
float32 current       # [A]
float32 temperature   # [degC]
uint32 error_flags    # 0: no error
