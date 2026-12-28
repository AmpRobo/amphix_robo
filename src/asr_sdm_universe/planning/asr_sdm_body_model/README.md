# asr_sdm_body_model

Where the body of the robot is behind its head. A library without ROS dependency, used by
`amphix_behavior_planner` (does an agent touch the body?) and `asr_sdm_planning_manager` (does the
body touch the map?).

A trajectory is the way of the head. The units behind follow it, but not exactly: in a turn of
0.7 m radius the tail swings out by 0.10 m. Two things say where they are:

- **Now**: the joint angles (`/control/joint_states`) and the lengths of the robot.
  `BodyModel::corners()` gives the axis of the body as a polyline: the nose, the yaw and the pitch
  axis of each joint, the tail.
- **From here on**: the controller turns the joints in proportion to the motion of the head
  (front-unit following, `FrontUnitFollowingController3D`). So given the joint angles now and the way
  of the head, the shape of the body follows for every point of that way, however fast the robot
  goes there. `BodyModel::predict()` calculates these shapes, `PredictedBody` holds them by arc
  length of the head.

```cpp
const BodyModel model(params);
const PredictedBody body = model.predict(way, 0.0, 0.05, head_axis, joint_angles);
const Vec3 tail = body.pointAt(1.5, body.length());  // with the head 1.5 m further on
```

12 m of way take 0.1 ms, a lookup 10 ns.

## Two sets of lengths

| | parameter | robot (`asr_sdm.urdf`) | controller |
|---|---|---|---|
| joint to joint | `joint_spacing` / `control_link_length` | 0.301 m | 0.25 m |
| head frame to first joint | `first_joint` | 0.216 m | 0.25 m |
| yaw to pitch axis | `yaw_to_pitch` | 0.038 m | 0 |
| tail behind the head frame | `rearLength()` | 1.083 m | 1.0 m |

The controller calculates with a `link_length` of 0.25 m, the joints of the robot are 0.301 m apart.
Its lengths decide on the joint angles, those of the robot on where that puts the body, so both are
needed here. If `kinematic_controller.link_length` or `damping` are changed, `body.control_*` of both
planners have to be changed with them.

## How good it is

Compared with 308 recorded drives of the complete simulation, from about 4000 moments on: 0.4 to 3 m
further on, the predicted body is off by at most 0.011 m (99 %: 0.005 m), given the way the head
really took. In the simulation the joints do what they are told and nothing slips. On the robot it
will be off by more.

## Tests

`test_body_model`: lengths, joint directions, the axes of the units in `asr_sdm.urdf`, the same joint
rates as the controller, a whole drive predicted from the way of the head, straight ways, turns, any
number of joints, bad input.
