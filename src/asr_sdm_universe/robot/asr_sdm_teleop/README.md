# asr_sdm_teleop

## Direct actuator control (PS4)

Run these commands from the AmphiX Robo workspace root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to asr_sdm_teleop
source install/local_setup.bash
ros2 launch asr_sdm_teleop asr_sdm_actuator_teleop.launch.py
```

This launches the gamepad driver and the teleop node. The node converts `/joy` messages directly into `asr_sdm_control_msgs/msg/ActuatorCmd` commands on `/control/asr_sdm/control_cmd_3d`. Use only one publisher on this topic. Leave `publish_control_cmd` off in the control manager when driving directly.

Set `num_links` to match the model (default 4, minimum 2). For three links, append `num_links:=3` to the launch command. The gamepad controls up to three joint pairs from the head. Any additional pairs stay at zero.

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
ros2 topic echo /control/asr_sdm/control_cmd_3d
```

With the default four links, tap △ to reset the targets, then briefly hold D-pad left. For `unit_id: 1`, `joint1_angle` (yaw, in milliradians) should increase and hold on release. `joint2_angle` (pitch) should stay at zero.

### Input loss and recovery

Monitoring starts with the first valid `/joy` message. If input stops for 0.3 seconds, the node commands zero screw speed every 0.3 seconds and holds all six joint targets. An invalid axis value or an incomplete message triggers the stop immediately.

When input resumes, release × and both triggers. The node holds the joint targets and keeps the screws stopped until it sees this release. Press a trigger again to drive.

### Stop and exit

Release both triggers, center the sticks and release the D-pad. Verify that `screw1_vel` and `screw2_vel` are zero for all units. Press `Ctrl+C` in the launch terminal, then stop the topic monitor with `Ctrl+C`.

On normal shutdown, the node sends a final zero-speed command with the last joint targets. A forced kill or power loss can prevent this command from reaching the receiver.
