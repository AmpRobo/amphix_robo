# asr_sdm_robot_layout

How many units the robot has, and what its joints and screws are called, from the URDF that
`robot_state_publisher` publishes on `/robot/robot_description`. So the number of units is set in one
place, `N` in `asr_sdm/urdf/asr_sdm.urdf.xacro`.

```cpp
#include <asr_sdm_robot_layout/robot_layout_subscription.hpp>

layout_sub_ = std::make_unique<amphix::RobotLayoutSubscription>(
  *node, "/robot/robot_description", [this](const amphix::RobotLayout & layout) {
    layout.numUnits();    // 4
    layout.joint_names;   // yaw, pitch of each joint, from the head to the tail
    layout.screw_names;   // left, right of each unit, from the head to the tail
  });
```

The callback is called once. If the joints change later, an error asks to restart the node. Without a
valid description, a warning is repeated every 5 s.

`robotLayoutFromUrdf()` reads a URDF without ROS. It goes by how the links are connected:

- The revolute joints form one chain from the head to the tail, yaw and pitch of each joint in turn.
- Each unit has two continuous joints, its screws, with `left` and `right` in their names.
- Other joints are ignored. Anything that does not fit, such as a revolute joint beside the chain, is an
  error.
