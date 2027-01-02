# UnitStatus.msg
# State of one screw-drive unit. Quantities that are not measured are NaN.

uint8 unit_id                   # 0 is the head unit, counting up towards the tail
bool online                     # false: no feedback from the unit
builtin_interfaces/Time stamp   # last feedback from the unit, 0 if there was none
float32 voltage                 # [V]
float32 temperature             # [degC]
uint32 error_flags              # 0: no error

ActuatorStatus[] joints         # joint behind the unit: yaw, pitch. Empty for the tail unit.
ActuatorStatus[] screws         # left, right
