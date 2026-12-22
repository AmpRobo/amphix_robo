# amphix_behavior_planner

Chooses the robot's **speed** along a given reference path and a **steering** direction away from
or back to it: one of nine heading changes (up-left, up, up-right, left, center, right, down-left,
down, down-right) relative to the path. The path itself belongs to other nodes. The decision
comes from a POMDP over the hidden intentions of nearby agents (which of its predicted paths each
one will take). The model follows [Context-POMDP](https://github.com/AdaCompNUS/context-pomdp) and is
solved on the CPU with [`hyp_despot`](../../common/hyp_despot).

```text
 nav_msgs/Path ───────────────► ~/input/path      ┌──────────────────────────┐
 nav_msgs/Odometry ───────────► ~/input/odometry  │  behavior_planner_node   │ ~/output/velocity_command
 autoware_perception_msgs/                        │  belief update           ├──► VelocityCommand
   PredictedObjects ──────────► ~/input/objects   │  HyP-DESPOT search (CPU) │ ~/output/detour_request
 ReferenceCorridor ───────────► ~/input/corridor  │  detour comparison       ├──► DetourRequest
                                                  │                          │ ~/debug/markers
                                                  └──────────────────────────┘──► MarkerArray
```

Each control period (default 3 Hz, as in Context-POMDP) the node:

1. updates the intention belief of every agent from how it moved since the last cycle,
2. moves the robot and agents ahead to when the command will take effect (see
   [Command latency](#command-latency)), samples scenarios from the belief and searches for
   `planning_time` (default 0.25 s),
3. publishes the best action, the speed to reach by the end of the period
   `target_speed = clamp(start_speed + a * period, 0, max_speed)`
   (Context-POMDP `WorldSimulator::UpdateCmds`; `start_speed` is the speed at the start of that
   period, and a target the model counts as stopped, up to `stop_speed`, is sent as 0), and the
   heading rate of the steering with the offsets and heading it leads to by the end of the period,
4. with `detour.enabled`, compares going around agents that stand on the path with staying on it, and
   requests the detour that is worth it (see [Detours](#detours)).

## Model

| | Context-POMDP | here |
| --- | --- | --- |
| Robot state | car pose, speed | arc length `s`, speed `v`, lateral / vertical offset and yaw / pitch heading offset in the path frame |
| Actions | 3 accelerations x 15 steering angles | `KEEP`, `ACCELERATE`, `DECELERATE` x 9 steerings = 27 (3 with `steering.enabled: false`) |
| Agents | up to 20 nearest; intentions = lane / sidewalk paths from the map | up to `belief.max_agents` (<= 20) nearest; intentions = the object's **predicted paths**, plus "keep current velocity" and "stop" |
| Agent motion | GAMMA (reactive) or path following, with noise | path following at the observed speed / constant velocity / stop, with speed and heading noise; agents do not react to the robot |
| Collision | car bounding box vs. agent boxes, only while the car moves | capsule along the heading at the robot's offset (`rear_length`, `front_length`, `radius`) vs. agent bounding spheres, only while the robot moves; 3D distance |
| Reward | crash `-1000 (v^2 + 0.5)`, terminal; `-0.1` for decelerating; `0.5 (v - v_max) / v_max` | same crash and deceleration terms; speed term `-0.5 abs(v - v_ref(s)) / v_max`; offset `-0.3 abs(d) / d_max` per axis; `-0.05` per turning axis |
| Goal | travel a fixed distance | `stop_at_path_end`: `v_ref` brakes into the path end (`goal_deceleration`); driving past it counts as a crash. Set it to `false` when the path is a moving horizon |
| Observation | discretized positions and speed | same: `s`, `v`, offsets, heading offsets and agent positions, binned by `obs_*_resolution` |
| Bounds | brake-until-stop lower bound, rule-based rollouts, time-to-goal upper bound | cruise-then-brake lower bound, rule-based rollouts (`policy_*` params), free-road upper bound |
| Belief update | per agent and intention: heading / distance likelihood of the observed move | same (`TransitionLikelihood`), mixed with the predictor's confidences (`belief.smoothing`) |

### Steering

The nine steering options are yaw rate left / 0 / right times pitch rate up / 0 / down, relative
to the reference path (`VelocityCommand.STEERING_*`). Actions are searched jointly with the speed:
`action = steering * 3 + speed`, so actions 0-2 are the speed actions going straight.

```text
   UP_LEFT    UP     UP_RIGHT          heading offsets in the path frame at the robot:
   LEFT     CENTER   RIGHT               tangent, left = world up x tangent, up = tangent x left
   DOWN_LEFT  DOWN   DOWN_RIGHT
```

- The robot is nonholonomic: it moves along its heading and turns at most
  `min(max_yaw_rate, max_curvature * v)` (same for pitch), so a stopped robot cannot steer.
  `CENTER` keeps the current heading offset; on a zero offset it follows the path, which turns
  the robot with it.
- Its lateral and vertical offsets stay in a corridor (`max_lateral_offset`,
  `max_vertical_offset`) that stands in for the free space the trajectory planner can use. At the
  edge the heading is turned back along the path. A corridor of 0 disables that axis.
- The heading offset is limited to `max_yaw_offset` / `max_pitch_offset`.
- The rollout policy keeps a swerve the search has started (heading already turned to a side the
  corridor leaves room to pass on), holds the course once beside the agent, and otherwise heads
  back to the path. It does not start a swerve itself, so that turning now is worth more than
  waiting a step. A swerve that will clear the agent does not brake for it, since turning needs
  speed.
- The leaf lower bound keeps the current speed and heading until it has to brake for the
  nearest threat (an agent in its line, one that could walk into it, or the path end). Context-POMDP's
  "brake now and stay" bound would value every leaf as stopped for good, and a swerve would never
  look better than waiting.

The command carries the measured offsets and heading offsets (`lateral_offset`, ...), the heading
rate of the action (`yaw_rate`, `pitch_rate`) and where it leads by the end of the period
(`target_*_offset`). Pitch here is + up; `planning_manager` pitch is + down.

With `steering.enabled: false` the planner is the speed-only planner: 3 actions, offsets ignored,
steering fields zero / `CENTER`.

### Detours

The steering of the search is a heading rate for the next step. To drive it, something has to turn
heading rates into a trajectory, and that does not work well with a planner that needs time to
replan: with a cost on leaving the path, the search turns at the last moment that still works. With
nothing executing its steering, it first chose to turn 2.0 to 2.9 m in front of a standing agent,
for one or two cycles at a time, and kept its speed because it could still have turned.

So with `detour.enabled` (and `steering.enabled: false`, which it requires) the decision is split:

- the search plans the **speed** along the path that is really driven, and never counts on a turn;
- `DetourPlanner` chooses the **side**, ahead of time and over whole manoeuvres.

Every cycle in which an agent slower than `detour.max_agent_speed` stands on the path within
`detour.lookahead`, it builds a path around it on each of the eight steering sides and rates them
and the path itself: it simulates the POMDP model (its rewards, agent motion and noise) over
scenarios from the intention belief for `detour.horizon` seconds, about 1 ms altogether. An agent
expected to walk off to the left is passed on the right. A side that is worth `value_margin` more
than staying for `commit_cycles` cycles in a row is requested from the trajectory planner.

- A detour stays `detour.clearance` further out than the collision distance and has to fit the
  corridor. Its ramps get shorter where the gentle ones do not fit.
- Other standing agents up to twice the lookahead ahead are part of it: agents close behind each
  other are passed in one go.
- Walking agents are left to the speed.
- The trajectory planner checks the detour and may refuse it, which closes that side for a while
  (`ReferenceCorridor.closed_sides`). Otherwise the detour becomes the new reference path, on which
  the agent is no longer in the way.
- Without a corridor for the current path there are no detours. An unknown map is not free space.

Agent intentions are indexed in the order the predictor publishes the paths. When the number of
paths of an object changes, its belief starts again from the prior: confidence-weighted paths,
`constant_velocity_prior`, `stop_prior`.

### Command latency

A command takes effect about one search after the observation it is based on, and the robot covers
0.1 m in that time at 0.4 m/s. The search therefore starts from the state `command_latency` later
(default: `solver.planning_time`):

- the robot goes on carrying out the previous command: it ramps to that target speed, holds it, and
  keeps turning if the command steers;
- each agent moves on under the intention the particle has drawn for it.

In simulation, without this the robot stopped up to 0.04 m inside the collision zone of a standing
agent, mostly by `MODE_EMERGENCY_STOP`; with it, 0.02 to 0.03 m outside. Set `command_latency`
higher when the objects arrive late, by their age. 0 turns it off.

When the robot will be in a collision zone by then, still moving, there is nothing left to search:
every action crashes in its first step at the same cost. The planner brakes, with `MODE_POMDP` and
a NaN `value`.

Checks outside the POMDP, on the observed state (Context-POMDP `WorldSimulator::ExecuteAction`):

- agent already inside the collision zone: `MODE_EMERGENCY_STOP`, target speed 0
- within `goal_tolerance` of the path end: `MODE_GOAL_REACHED`, decelerate
- no path, robot more than `max_path_deviation` from it, or odometry older than
  `odometry_timeout`: target speed 0

## Topics

| Topic | Type | |
| --- | --- | --- |
| `~/input/path` | `nav_msgs/msg/Path` | Reference path. Its frame is the planning frame. Set `path_transient_local: true` for a latched publisher |
| `~/input/odometry` | `nav_msgs/msg/Odometry` | Robot position; speed = norm of the twist; heading = body +x of the orientation |
| `~/input/objects` | `autoware_perception_msgs/msg/PredictedObjects` | Agents: pose, twist (object frame), shape, `predicted_paths` with confidences. Optional: without it the road is treated as free |
| `~/input/corridor` | `asr_sdm_planning_msgs/msg/ReferenceCorridor` | Free space beside the reference path, and sides that are closed. Only with `detour.enabled` |
| `~/output/detour_request` | `asr_sdm_planning_msgs/msg/DetourRequest` | Side, rough shape and keep-out spheres of a detour, every cycle while it is wanted. Only with `detour.enabled` |
| `~/output/velocity_command` | `asr_sdm_planning_msgs/msg/VelocityCommand` | `target_speed`, `acceleration`, `action`, `steering`, `yaw_rate` / `pitch_rate`, measured and target offsets, `mode`, progress on the path, search statistics |
| `~/debug/markers` | `visualization_msgs/msg/MarkerArray` | Robot body at its offset (green accelerate, yellow keep, red decelerate), steering arrow (cyan when turning), requested detour (cyan line), agents, intention paths with opacity = probability |

Odometry and objects in another frame are transformed into the path frame with tf2.

`launch/amphix_behavior_planner.launch.py` remaps them to `/planning/reference_path`,
`/visual_slam/odom`, `/perception/object_recognition/objects` and
`/planning/velocity_command` (launch arguments `path_topic`, `odom_topic`, `objects_topic`,
`command_topic`, `corridor_topic`, `detour_topic`, plus `steering`, `detour` and
`path_transient_local`).

## Integration

`asr_sdm_planning_manager` publishes the reference path and `traj_server` applies the speed, by
time scaling of the trajectory (see its README):

```bash
ros2 launch asr_sdm_planning_manager asr_sdm_planning_manager.launch.py use_behavior_planner:=true
ros2 launch planning_simulator planning_simulator.launch.py planning:=enable behavior:=enable
```

Both start this node with `steering:=false` and `detour:=true`; `use_detours:=false` leaves only the
speed.

Nothing in the stack publishes `PredictedObjects` yet. Without them the road counts as free, so
the robot does not react to agents. `fake_objects_publisher.py` stands in for perception, here
with an object (x, y, z, velocity, radius) that crosses when the robot comes within 3 m:

```bash
ros2 run amphix_behavior_planner fake_objects_publisher.py --ros-args \
  -p "objects:=[-2.0, -1.6, 1.0,  0.0, 0.35, 0.0,  0.3]" -p trigger_distance:=3.0 \
  -r objects:=/perception/object_recognition/objects -r odom:=/control/asr_sdm/odom
```

`hold_time` makes it stand there first; `travel_distance` is how far it goes before it disappears.

## Parameters

All parameters, with their Context-POMDP names, are in
[`config/amphix_behavior_planner.param.yaml`](config/amphix_behavior_planner.param.yaml).
The defaults match this robot (`max_speed` 0.4 m/s like `planning_manager`'s `max_vel`).
The search settings follow Context-POMDP, except more scenarios (50 instead of 5) and 4
threads. `solver.planning_time` must stay below `1 / control_rate`.

## Build and run

```bash
colcon build --packages-up-to amphix_behavior_planner
ros2 launch amphix_behavior_planner amphix_behavior_planner.launch.py path_topic:=/my/path
```

The model has no GPU implementation, so it runs on the CPU whichever way `hyp_despot` was built.
A CUDA build of `hyp_despot` (`-DHYP_DESPOT_CUDA=AUTO|ON`) only means the executables here are
device-linked, which needs `nvcc`; `CMakeLists.txt` handles that from `hyp_despot_WITH_CUDA`.

HyP-DESPOT keeps its configuration in globals, so one process holds one `BehaviorPlanner`.

## Tests

```bash
colcon test --packages-select amphix_behavior_planner && colcon test-result --verbose
```

- `test_reference_path`: arc-length path, projection, extension past the ends, path frame
- `test_velocity_pomdp`: robot and agent transitions, moving ahead by the latency, action encoding,
  steering kinematics and limits, collisions at an offset, rewards, rollout policy (speed and
  steering), bounds
- `test_intention_belief`: priors, Bayes update toward the followed path, reset, timeout, sampling
- `test_detour_planner`: which side, corridor and closed sides, commitment, shape and clearance,
  agents beside and behind each other
- `test_behavior_planner`: full search cycles: accelerate on a free road, brake for an obstacle,
  yield to a crossing agent but not to one walking away, emergency stop, goal; measured pose in
  the path frame; closed loop around an agent standing on the path (waits without steering, goes
  around and back with it); closed loop with commands that act 0.25 s late

## Layout

```text
include/amphix_behavior_planner/
  reference_path.hpp     polyline with arc length
  types.hpp              parameters, observations, planning context
  velocity_pomdp.hpp     DSPOMDP: state, Step, reward, bounds, rollout policy
  intention_belief.hpp   per-agent intention belief and particle sampling
  behavior_planner.hpp   one planning cycle (ROS-free)
  detour_planner.hpp     sides to pass standing agents on (ROS-free)
src/behavior_planner_node.cpp   ROS 2 node
scripts/fake_objects_publisher.py   PredictedObjects without perception
```

## Not done yet

- Nothing executes the steering of the search itself (`steering.enabled: true`). Do not feed its speed
  to a robot that does not turn: it expects to move aside, and brakes later than the speed-only
  planner would. Detours take its place.
- No detour starts from inside the collision zone: when an agent appears that close, the robot stops
  and waits until it has left. It cannot reverse to make room.
- An agent may walk into the collision margin of a robot that has stopped for it: only a moving
  robot is charged for a collision, so where it stops leaves no extra room.
- The corridor of the search's own steering (`max_lateral_offset`, ...) does not know the map. Detours
  use the one from the trajectory planner.
- No GPU (`Dvc_*`) model, so `Globals::config.useGPU` stays off.
- Agents are not reactive (Context-POMDP's GAMMA / attentive mode is not ported).
