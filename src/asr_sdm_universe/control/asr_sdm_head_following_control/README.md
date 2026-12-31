# ASR-SDM head-following control

This package contains the 3D head-following control algorithms. The
controller uses `asr_sdm_control_msgs/msg/RobotCommand`. The libraries are
consumed by `asr_sdm_control_manager`; ROS nodes are intentionally kept out of
this package.

## Libraries

- `front_unit_following_controller_3d_core`: spatial front-unit following controller.

A normal build only requires the C++ algorithm libraries:

```bash
cd ~/asr_sdm_robo
source /opt/ros/jazzy/setup.bash
colcon build --packages-select asr_sdm_head_following_control
source install/setup.bash
```

## Optional plotting demo

The 3D plotting program requires Matplot++. Install it, then enable the demo
explicitly:

```bash
./setup-dev-env.sh --common  # builds Matplot++ from source

colcon build \
  --packages-select asr_sdm_head_following_control \
  --cmake-args -DBUILD_CONTROLLER_DEMOS=ON
source install/setup.bash

ros2 run asr_sdm_head_following_control front_unit_following_controller_test_3d
```

This is an offline plotting demo, not a ROS node.
