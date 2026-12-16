# amphix_velocity_planner

Chooses the robot's **longitudinal speed** along a given reference path. The path, and keeping
to it, belong to other nodes; this one only decides how fast to go. The decision comes from a
POMDP over the hidden intentions of nearby agents (which of its predicted paths each one will
take). The model follows [Context-POMDP](https://github.com/AdaCompNUS/context-pomdp) and is
solved on the CPU with [`hyp_despot`](../../common/hyp_despot).

```text
 nav_msgs/Path ───────────────► ~/input/path      ┌──────────────────────────┐
 nav_msgs/Odometry ───────────► ~/input/odometry  │  velocity_planner_node   │ ~/output/velocity_command
 autoware_perception_msgs/                        │  belief update           ├──► VelocityCommand
   PredictedObjects ──────────► ~/input/objects   │  HyP-DESPOT search (CPU) │ ~/debug/markers
                                                  └──────────────────────────┘──► MarkerArray
```

Each control period (default 3 Hz, as in Context-POMDP) the node:

1. updates the intention belief of every agent from how it moved since the last cycle,
2. samples scenarios from that belief and searches for `planning_time` (default 0.25 s),
3. publishes the best action and the speed to reach by the end of the period:
   `target_speed = clamp(current_speed + a * period, 0, max_speed)`
   (Context-POMDP `WorldSimulator::UpdateCmds`).

## Model

| | Context-POMDP | here |
| --- | --- | --- |
| Robot state | car pose, speed | arc length `s` and speed `v` on the reference path |
| Actions | 3 accelerations x 15 steering angles | `KEEP`, `ACCELERATE`, `DECELERATE` (steering left to the path follower) |
| Agents | up to 20 nearest; intentions = lane / sidewalk paths from the map | up to `belief.max_agents` (<= 20) nearest; intentions = the object's **predicted paths**, plus "keep current velocity" and "stop" |
| Agent motion | GAMMA (reactive) or path following, with noise | path following at the observed speed / constant velocity / stop, with speed and heading noise; agents do not react to the robot |
| Collision | car bounding box vs. agent boxes, only while the car moves | capsule along the path (`rear_length`, `front_length`, `radius`) vs. agent bounding spheres, only while the robot moves; 3D distance |
| Reward | crash `-1000 (v^2 + 0.5)`, terminal; `-0.1` for decelerating; `0.5 (v - v_max) / v_max` | same crash and deceleration terms; speed term `-0.5 abs(v - v_ref(s)) / v_max` |
| Goal | travel a fixed distance | `stop_at_path_end`: `v_ref` brakes into the path end (`goal_deceleration`); driving past it counts as a crash. Set it to `false` when the path is a moving horizon |
| Observation | discretized positions and speed | same: `s`, `v` and agent positions, binned by `obs_*_resolution` |
| Bounds | brake-until-stop lower bound, rule-based rollouts, time-to-goal upper bound | brake-until-stop lower bound, rule-based rollouts (`policy_*` params), free-road upper bound |
| Belief update | per agent and intention: heading / distance likelihood of the observed move | same (`TransitionLikelihood`), mixed with the predictor's confidences (`belief.smoothing`) |

Agent intentions are indexed in the order the predictor publishes the paths. When the number of
paths of an object changes, its belief starts again from the prior: confidence-weighted paths,
`constant_velocity_prior`, `stop_prior`.

Checks outside the POMDP (Context-POMDP `WorldSimulator::ExecuteAction`):

- agent already inside the collision zone: `MODE_EMERGENCY_STOP`, target speed 0
- within `goal_tolerance` of the path end: `MODE_GOAL_REACHED`, decelerate
- no path, robot more than `max_path_deviation` from it, or odometry older than
  `odometry_timeout`: target speed 0

## Topics

| Topic | Type | |
| --- | --- | --- |
| `~/input/path` | `nav_msgs/msg/Path` | Reference path. Its frame is the planning frame. Set `path_transient_local: true` for a latched publisher |
| `~/input/odometry` | `nav_msgs/msg/Odometry` | Robot position; speed = norm of the twist |
| `~/input/objects` | `autoware_perception_msgs/msg/PredictedObjects` | Agents: pose, twist (object frame), shape, `predicted_paths` with confidences. Optional: without it the road is treated as free |
| `~/output/velocity_command` | `amphix_velocity_planner/msg/VelocityCommand` | `target_speed`, `acceleration`, `action`, `mode`, progress on the path, search statistics |
| `~/debug/markers` | `visualization_msgs/msg/MarkerArray` | Robot body (green accelerate, yellow keep, red decelerate), agents, intention paths with opacity = probability |

Odometry and objects in another frame are transformed into the path frame with tf2.

`launch/amphix_velocity_planner.launch.py` remaps them to `/planning/reference_path`,
`/visual_slam/odom`, `/perception/object_recognition/objects` and
`/planning/velocity_command` (launch arguments `path_topic`, `odom_topic`, `objects_topic`,
`command_topic`). Nothing in the stack publishes a reference `nav_msgs/Path` or
`PredictedObjects` yet, and nothing consumes `VelocityCommand`: wire them when integrating.

## Parameters

All parameters, with their Context-POMDP names, are in
[`config/amphix_velocity_planner.param.yaml`](config/amphix_velocity_planner.param.yaml).
The defaults match this robot (`max_speed` 0.4 m/s like `planning_manager`'s `max_vel`).
The search settings follow Context-POMDP, except more scenarios (50 instead of 5) and 4
threads. `solver.planning_time` must stay below `1 / control_rate`.

## Build and run

```bash
colcon build --packages-up-to amphix_velocity_planner
ros2 launch amphix_velocity_planner amphix_velocity_planner.launch.py path_topic:=/my/path
```

The model has no GPU implementation, so it runs on the CPU whichever way `hyp_despot` was built.
A CUDA build of `hyp_despot` (`-DHYP_DESPOT_CUDA=AUTO|ON`) only means the executables here are
device-linked, which needs `nvcc`; `CMakeLists.txt` handles that from `hyp_despot_WITH_CUDA`.

HyP-DESPOT keeps its configuration in globals, so one process holds one `VelocityPlanner`.

## Tests

```bash
colcon test --packages-select amphix_velocity_planner && colcon test-result --verbose
```

- `test_reference_path`: arc-length path, projection, extension past the ends
- `test_velocity_pomdp`: robot and agent transitions, collisions, rewards, rollout policy, bounds
- `test_intention_belief`: priors, Bayes update toward the followed path, reset, timeout, sampling
- `test_velocity_planner`: full search cycles: accelerate on a free road, brake for an obstacle,
  yield to a crossing agent but not to one walking away, emergency stop, goal

## Layout

```text
include/amphix_velocity_planner/
  reference_path.hpp     polyline with arc length
  types.hpp              parameters, observations, planning context
  velocity_pomdp.hpp     DSPOMDP: state, Step, reward, bounds, rollout policy
  intention_belief.hpp   per-agent intention belief and particle sampling
  velocity_planner.hpp   one planning cycle (ROS-free)
src/velocity_planner_node.cpp   ROS 2 node
msg/VelocityCommand.msg
```

## Not done yet

- Nothing applies the command: `traj_server` still times the B-spline itself. Feeding
  `target_speed` back (time scaling of the trajectory, or a speed limit for the controller) is
  the integration step.
- No GPU (`Dvc_*`) model, so `Globals::config.useGPU` stays off.
- Agents are not reactive (Context-POMDP's GAMMA / attentive mode is not ported).
