# asr_sdm_teleop

## Direct actuator control (PS4)

Run these commands from the AmphiX Robo workspace root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to asr_sdm_teleop
source install/local_setup.bash
ros2 launch asr_sdm_teleop asr_sdm_actuator_teleop.launch.py
```

This launches the gamepad driver and the teleop node. The node converts `/joy` messages directly into `asr_sdm_control_msgs/msg/ActuatorCmd` commands on `/robot/asr_sdm/actuator_cmd`. `asr_sdm_hardware` listens there. Use only one publisher on this topic: `asr_sdm_control_manager` sends its commands there as well when `publish_control_cmd` is `true`.

The number of units comes from `/robot/robot_description`; until it is there, the node sends nothing. The launch file starts `robot_state_publisher` with the `asr_sdm` model for that. If one is running already, add `description:=disable`. All screws are driven, but the gamepad has controls for the first three joints only. Further joints get no command.

To send `RobotCommand` to the kinematic controller instead, use `asr_sdm_teleop.launch.py`.

### Controls

| Control | Action |
|---|---|
| R2 | Drive forward, up to 20 rad/s. |
| L2 | Drive in reverse, up to 20 rad/s. |
| Release both triggers | Stop all screws. |
| Cross (×) | Stop the screws. Joint controls remain active. Release × and both triggers before driving again. |
| Left stick left / right | Increase / decrease front yaw. |
| Left stick up / down | Increase / decrease front pitch. |
| D-pad left / right | Increase / decrease middle yaw. |
| D-pad up / down | Increase / decrease middle pitch. |
| Right stick left / right | Increase / decrease rear yaw. |
| Right stick up / down | Increase / decrease rear pitch. |
| Triangle (△) | Reset all six joint targets to zero. Screw speeds are unchanged. |

Hold a stick or D-pad direction to change the joint target at up to 0.5 rad/s, within ±1 rad. Release it to hold the current target.

### Check input and output

Keep the launch terminal open. In a second terminal, run these commands from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 topic echo /joy --field buttons
```

With both triggers released, press D-pad left. The 14th value (`buttons[13]`) should change from `0` to `1` and return to `0` on release. Press `Ctrl+C` in the second terminal, then run the following command.

```bash
ros2 topic echo /robot/asr_sdm/actuator_cmd
```

Tap △ to reset the targets, then briefly hold D-pad left. For `unit_id: 1`, the first value of `joint_positions` (yaw, in radians) should increase and hold on release. The second value (pitch) should stay at zero. The tail unit (`unit_id: 3`) has no joint behind it, so its `joint_positions` is empty.

### Input loss and recovery

Monitoring starts with the first valid `/joy` message. If input stops for 0.3 seconds, the node commands zero screw speed every 0.3 seconds and holds all six joint targets. An invalid axis value or an incomplete message triggers the stop immediately.

When input resumes, release × and both triggers. The node holds the joint targets and keeps the screws stopped until it sees this release. Press a trigger again to drive.

### Stop and exit

Release both triggers, center the sticks and release the D-pad. Verify that both `screw_velocities` (left and right, in rad/s) are zero for all four units. Press `Ctrl+C` in the launch terminal, then stop the topic monitor with `Ctrl+C`.

On normal shutdown, the node sends a final zero-speed command with the last joint targets. A forced kill or power loss can prevent this command from reaching the receiver.
