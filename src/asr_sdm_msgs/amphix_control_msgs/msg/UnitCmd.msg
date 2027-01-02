# UnitCmd.msg
# Command to one screw-drive unit.

uint8 unit_id                # 0 is the head unit, counting up towards the tail

# Joint behind the unit: yaw, pitch [rad]. Empty: no command, as for the tail unit.
# Positive yaw turns the unit in front of the joint to the left, positive pitch turns it down.
# This is opposite to the URDF joints, see joint_signs of asr_sdm_control_manager.
float64[] joint_positions

# left, right [rad/s]. Forward is positive for the left and negative for the right screw.
# Empty: no command. That does not stop the screws, send 0 to stop them.
float64[] screw_velocities
