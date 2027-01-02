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
 sensor_msgs/JointState ──────► ~/input/joint_states                         │ ~/debug/markers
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
   period, a target the model counts as stopped, up to `stop_speed`, is sent as 0, and `KEEP` does
   not hold back a trajectory that is getting faster, see [Speed limit](#speed-limit)), and the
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
| Collision | car bounding box vs. agent boxes, only while the car moves | the jointed body behind the head (see [Body](#body)) vs. agent bounding spheres, also while the robot stands; 3D distance |
| Reward | crash `-1000 (v^2 + 0.5)`, terminal; `-0.1` for decelerating; `0.5 (v - v_max) / v_max` | same crash and deceleration terms; up to `-10` per step for an agent within `collision_margin`; speed term `-0.5 abs(v - v_ref(s)) / v_max`; offset `-0.3 abs(d) / d_max` per axis; `-0.05` per turning axis |
| Goal | travel a fixed distance | `stop_at_path_end`: `v_ref` brakes into the path end (`goal_deceleration`); driving past it counts as a crash. Set it to `false` when the path is a moving horizon |
| Observation | discretized positions and speed | same: `s`, `v`, offsets, heading offsets and agent positions, binned by `obs_*_resolution` |
| Bounds | brake-until-stop lower bound, rule-based rollouts, time-to-goal upper bound | best of stopping, driving on, and stopping for the next agent; the better of two rule-based rollouts, passing in time or yielding (`policy_*` params); free-road upper bound |
| Belief update | per agent and intention: heading / distance likelihood of the observed move | same (`TransitionLikelihood`), mixed with the predictor's confidences (`belief.smoothing`) |

### Body

The odometry frame is in the head. From there the body reaches 0.1 m forward and 1.1 m back, and its
links follow the head along the path. So the head can be past an agent whose way the body still
blocks, for another 3 s at full speed.

- **Shape.** The links follow the head only roughly; in a turn the tail swings out. Where they are is
  calculated from the joint angles (`~/input/joint_states`), and where they will be from the rule the
  controller turns the joints by ([`asr_sdm_body_model`](../asr_sdm_body_model/)). That does not
  depend on the speed, so the shapes along the path are calculated once per cycle
  (`PlanningContext::body`), and once for every detour that is compared. The search only looks them
  up. `robot.radius` has 0.05 m around the axis of the body for what is left: errors of the
  prediction, the tracking of the head, slip.
- **How many joints** there are comes from `~/input/robot_description`. If the body is longer than
  `robot.rear_length` with them, its length is used instead. The joint angles can be used of up to 12
  joints.
- **Without joint angles** (none for `body.joint_states_timeout`, no robot description, or
  `body.use_joint_states: false`) the body is taken to lie on the path like a rope pulled along: four
  links, from `rear_length` behind the reference point to `front_length` in front of it. A new reference path starts at the head; behind
  its start the links lie where the head has been, which the planner remembers from the odometry.
  With `steering`, which leaves the path, the links are taken as straight along the heading. The log
  says which of the two is in use.
- **Contact** with an agent is a crash, also when the robot stands. Context-POMDP only charges a
  moving car. Here that made it safe to stop in the middle of an agent's way and be walked into.
- **Within `collision_margin`** of an agent, `proximity_penalty` makes the robot wait further back.
  Driving toward one in front at that distance is still a crash. Driving on with one beside the body
  is not: it gets the body out of the way, and stopping would keep it there.
- **Going first or waiting.** The rollouts and bounds compare when an agent is near a point of the
  path with when the body lies there, from the nose arriving to the tail leaving, and how far off the
  path each part of the body passes it (`freeDistance()`). They wait in front of the first point
  where the two overlap. If an agent would run into the body when it stops, and not when it drives
  on, they drive on. A second rollout lets every crossing agent go first. Without it, one that may
  just fail to pass in time makes every action look bad, and the robot decides too late.

Measured in closed loop with ideal tracking (the program is not part of this package), against agents
that cross without looking out for the robot, over arrival times around the robot's own:

| crossing agent | robot touched, before | now |
| --- | --- | --- |
| constant speed | 16 of 60 | 0 of 60 |
| speed changing by +-30 % | 11 of 60 | 0 of 60 |
| speed changing by +-60 % | 16 of 60 | 5 of 60 |

The time to the goal stayed the same (38 s for 13 m). An agent that speeds up a lot once the robot
has started to cross can still reach the body: the model expects agents to keep their speed, with
noise.

That was with a body that lies on the path. With one whose joints follow the head, telling the
planner the joint angles makes a difference where it has to get out of the way twice, and none
elsewhere:

| encounter, 150 runs | robot touched, body on the path | with joint angles |
| --- | --- | --- |
| crossing, oncoming, same direction | 0 | 0 |
| oncoming, turns toward the robot 4 m away | 44 | 30 |
| the same with no room above and below | 52 | 49 |

In the complete simulation, 36 pairs of runs with agents that turn toward the robot showed no
difference: 8 were touched with either.

### Speed limit

The robot follows a trajectory that a command can slow down but not speed up, and that is slower than
`max_speed` at both ends and in turns. When the poses of `~/input/path` are stamped with when the
trajectory gets there, their differences give its speed between them. The model then takes the lower
of that and `max_speed`

- as the fastest the robot can go there, whatever the action,
- as the reference speed `v_ref(s)`, so that being that slow costs nothing,
- for how long the body lies on a point ahead of it, which decides about going first.

At the speed of the trajectory, `KEEP` means going along with it, also when it gets faster, and the
command then leaves it room to. Stamps that are missing, all the same, or not in order are ignored.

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
- The leaf lower bound keeps the heading and drives on until it has to stop for an agent or the path
  end. Context-POMDP's "brake now and stay" bound would value every leaf as stopped for good, and a
  swerve would never look better than waiting.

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

Every cycle in which the robot is going to meet an agent on the path within `detour.lookahead`, it
builds a path around it on each of the eight steering sides and rates them and the path itself: it
simulates the POMDP model (its rewards, agent motion and noise) over scenarios from the intention
belief for `detour.horizon` seconds, about 5 ms altogether and up to 17 ms. An agent expected to walk
off to the left is passed on the right. When a detour is worth `value_margin` more than staying for
`commit_cycles` cycles in a row, the best one is requested from the trajectory planner.

**When there is no time.** An agent that turns toward the robot a few metres in front of it leaves one
or two cycles in which there is still a way around. Stopping does not help against one that keeps
coming, and with every moment there is less room left to turn. So where the robot is going to meet a
moving agent less than half the lookahead ahead,

- a detour that is worth it is requested at once, without waiting for `commit_cycles`, and the
  trajectory planner may bring it closer to the agent than usual before it has to refuse it,
- and if the robot will probably be run into on its path, and also on the best detour that keeps the
  collision margin, or there is none, one that only keeps `detour.urgent_margin` (0.05 m beyond the
  radii, and as much again as its clearance) will do.

In front of an agent that stands still, waiting is safe, and this does not apply.

**Where they meet.** An agent is gone around where it will be when the robot passes, not where it is
now. For each intention of at least `detour.min_probability` (and the likeliest one), agent and robot
are moved ahead together, the robot at the speed its trajectory allows. What counts at each moment
is the part of the path the body lies on then, from tail to nose, give or take
`detour.timing_margin` seconds:

- An agent on the path that has left by then is no reason for a detour, and one beside the path that
  is on its way here is.
- An oncoming agent is passed halfway. It can walk where the tail has just been, so the way around it
  is no longer than for a standing one plus what it walks beside the body.
- A slower one going the same way is overtaken, if the robot can get past it within twice the
  lookahead and the known map. Otherwise it is followed.
- A crossing agent moves on sideways while the body is there, which mostly takes more room than the
  corridor has. Then the speed decides, as before. Behind one that is almost across there is room.

**A detour on a detour.** The side offset counts from the path without detours
(`ReferenceCorridor.nominal_left`, `nominal_up`), and that is where the detour ends. When the agent
changes its way, the new detour takes the place of the old one. Counted from the present path, the
two would add up and soon leave the corridor.

The rating differs from the search in one thing: the noise on the speed of a slow agent is at most
half its speed. Cut off at standing still, the full `agent_speed_noise` makes an agent at 0.05 m/s
twice as fast on average, and the robot followed it for good.

- A detour stays `detour.clearance` further out than the collision distance and has to fit the
  corridor. Its ramps get shorter where the gentle ones do not fit.
- Other agents met up to twice the lookahead ahead are part of it: agents close behind each other are
  passed in one go.
- Agents faster than `detour.max_agent_speed` are left to the speed. 0.15 restricts detours to
  standing agents.
- The request says until when each place is taken (`DetourRequest.keep_out_until`), so that later
  replans do not go around an agent that has left.
- The trajectory planner checks the detour and may refuse it, which closes that side for a while
  (`ReferenceCorridor.closed_sides`). Otherwise the detour becomes the new reference path, on which
  the agent is no longer in the way.
- So the request lists every side that is worth more than staying, best first
  (`DetourRequest.options`), and the trajectory planner takes the first one it can drive. Asked for
  one per cycle, each refusal cost a third of a second in which the robot braked, and an agent that
  kept coming ran into it. When it is urgent, the list also has the ways that pass closely.
- Without a corridor for the current path there are no detours. An unknown map is not free space.

Measured in closed loop with ideal tracking and detours taken over as asked for (the program is not
part of this package), 13 m on a straight path with 1 m of room to each side. The agent looks out for
nobody:

| agent | robot touched, standing agents only | now | mean time before | now |
| --- | --- | --- | --- | --- |
| oncoming, 0.2 to 0.6 m/s, speed changing by up to 30 % | 33 of 60 | 0 of 60 | 52 s | 33 s |
| same direction, 0.05 to 0.3 m/s | 0 of 18 | 0 of 18, 12 overtaken | 61 s, 3 never arrived | 35 s |
| crossing, straight or at an angle | 0 of 129 | 0 of 129 | 38 s | 36 s |
| oncoming, turns toward the robot 4 m in front of it | 13 of 60 | 7 of 60 | 48 s | 36 s |

In the last row the two columns fail in different cases. A robot that waits on its path is run into by
agents that drift slowly (0.05 m/s, 11 of the 13); one that drifts faster has left the path when it
gets there. The robot that has moved aside is followed there. 5 of the 7 that are left cannot be
avoided by a robot at 0.4 m/s and 0.2 rad/s, even if it knew where the agent goes: the agent comes at
0.6 m/s and drifts at 0.2 m/s. The close passes leave little room, 0.06 m at the least.

In the full simulation, with maps and the trajectory planner, an oncoming agent (0.4 or 0.6 m/s) that
turned toward the robot at 4 m touched it in 19 of 72 runs, 10 of them with that fastest agent. With
detours that waited for `commit_cycles` and always kept the collision margin it was 36 of 72.

Where an obstacle leaves no room beside the path the robot stops, as before, and an agent that does
not stop walks into it.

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

In the closed-loop test, without this the robot stops 0.08 m inside the collision zone of a standing
agent, by `MODE_EMERGENCY_STOP`; with it, 0.03 m outside. Set `command_latency`
higher when the objects arrive late, by their age. 0 turns it off.

When the robot will be in a collision zone by then, still moving, there is nothing left to search:
every action crashes in its first step at the same cost. The planner brakes, with `MODE_POMDP` and
a NaN `value`.

Checks outside the POMDP, on the observed state (Context-POMDP `WorldSimulator::ExecuteAction`):

- agent touching the body, or in front of the nose within `collision_margin`: `MODE_EMERGENCY_STOP`,
  target speed 0. One beside the body is left to the search.
- within `goal_tolerance` of the path end: `MODE_GOAL_REACHED`, decelerate
- no path, robot more than `max_path_deviation` from it, or odometry older than
  `odometry_timeout`: target speed 0

## Topics

| Topic | Type | |
| --- | --- | --- |
| `~/input/path` | `nav_msgs/msg/Path` | Reference path. Its frame is the planning frame. Pose stamps, if any, are when its trajectory is there (see [Speed limit](#speed-limit)). Set `path_transient_local: true` for a latched publisher |
| `~/input/odometry` | `nav_msgs/msg/Odometry` | Robot position; speed = norm of the twist; heading = body +x of the orientation |
| `~/input/objects` | `autoware_perception_msgs/msg/PredictedObjects` | Agents: pose, twist (object frame), shape, `predicted_paths` with confidences. Optional: without it the road is treated as free |
| `~/input/joint_states` | `sensor_msgs/msg/JointState` | Angles of the joints in the robot description; other names are ignored. Optional, see [Body](#body) |
| `~/input/robot_description` | `std_msgs/msg/String` | URDF from `robot_state_publisher` (latched): which joints there are. Optional, see [Body](#body) |
| `~/input/corridor` | `asr_sdm_planning_msgs/msg/ReferenceCorridor` | Free space beside the reference path, where the path without detours is, and sides that are closed. Only with `detour.enabled` |
| `~/output/detour_request` | `asr_sdm_planning_msgs/msg/DetourRequest` | Side, rough shape and keep-out spheres of the detours worth taking, best first, every cycle while one is wanted. Only with `detour.enabled` |
| `~/output/velocity_command` | `asr_sdm_planning_msgs/msg/VelocityCommand` | `target_speed`, `acceleration`, `action`, `steering`, `yaw_rate` / `pitch_rate`, measured and target offsets, `mode`, progress on the path, search statistics |
| `~/debug/markers` | `visualization_msgs/msg/MarkerArray` | Robot body at its offset (green accelerate, yellow keep, red decelerate), steering arrow (cyan when turning), requested detour (cyan line), agents, intention paths with opacity = probability |

Odometry and objects in another frame are transformed into the path frame with tf2.

`launch/amphix_behavior_planner.launch.py` remaps them to `/planning/reference_path`,
`/visual_slam/odom`, `/perception/object_recognition/objects` and
`/planning/velocity_command` (launch arguments `path_topic`, `odom_topic`, `objects_topic`,
`command_topic`, `joint_states_topic`, `robot_description_topic`, `corridor_topic`, `detour_topic`, plus
`steering`, `detour` and `path_transient_local`).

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

Its search threads share the lower bound, and `despot::DefaultPolicy` is not made for that: it keeps
the depth a rollout started from in a member, and a thread that changes it cuts the rollouts of the
others short. With 4 threads the search then valued driving into a collision 10 s ahead at almost 0,
where one thread saw it. `BestRollout` in `velocity_pomdp.cpp` therefore makes its policies for each
call. Do the same with any other policy handed to the solver.

## Tests

```bash
colcon test --packages-select amphix_behavior_planner && colcon test-result --verbose
```

- `test_reference_path`: arc-length path, history before the start, speed limit from times,
  projection, extension past the ends, path frame
- `test_velocity_pomdp`: robot and agent transitions, moving ahead by the latency, action encoding,
  steering kinematics and limits, no faster than the trajectory, body on a bend and on a new path,
  body from the joint angles (same as on the path where that is straight, nobody touched in a turn
  where nothing has to be waited for), contact when moving and stopped,
  collisions at an offset, going first or waiting, rewards, rollout policy (speed and steering),
  bounds, rollouts of several threads at once
- `test_intention_belief`: priors, Bayes update toward the followed path, reset, timeout, sampling
- `test_detour_planner`: which side, corridor and closed sides, commitment and urgency, close passes
  when there is no other way, other sides in case the best is refused, shape and clearance, agents
  beside and behind each other; moving
  agents: which ones are met and where, the whole body clear of them on the way around, overtaking,
  unlikely intentions, a new detour in place of the old one, end of the keep-out spheres
- `test_behavior_planner`: full search cycles: accelerate on a free road, brake for an obstacle,
  yield to a crossing agent but not to one walking away, emergency stop, goal; measured pose in
  the path frame; body still on the old path after a new one; closed loop around an agent standing
  on the path (waits without steering, goes around and back with it); closed loop with an agent
  crossing at different times, also where the trajectory is slow, which must not touch the body; a
  trajectory that speeds up is not held back; one and four search threads see the same distant
  collision; closed loop with commands that act 0.25 s late

## Layout

```text
include/amphix_behavior_planner/
  reference_path.hpp     polyline with arc length
  types.hpp              parameters, observations, planning context
  body_prediction.hpp    shapes of the body along a path, from the joint angles
  velocity_pomdp.hpp     DSPOMDP: state, Step, reward, bounds, rollout policy
  intention_belief.hpp   per-agent intention belief and particle sampling
  behavior_planner.hpp   one planning cycle (ROS-free)
  detour_planner.hpp     sides to pass agents on, and where (ROS-free)
src/behavior_planner_node.cpp   ROS 2 node
scripts/fake_objects_publisher.py   PredictedObjects without perception
```

## Not done yet

- Nothing executes the steering of the search itself (`steering.enabled: true`). Do not feed its speed
  to a robot that does not turn: it expects to move aside, and brakes later than the speed-only
  planner would. Detours take its place.
- No detour starts from inside the collision zone: when an agent appears that close, the robot stops
  and waits until it has left. It cannot reverse to make room.
- The planner does not reckon with agents that change their speed a lot (see [Body](#body)), or that
  turn toward the robot at the last moment (see [Detours](#detours)).
- The prediction of the body takes the controller at its word: joints that lag, and units that slip
  or drift in a current, are only covered by `robot.radius`. Not measured on the robot yet.
- The corridor of the search's own steering (`max_lateral_offset`, ...) does not know the map. Detours
  use the one from the trajectory planner.
- No GPU (`Dvc_*`) model, so `Globals::config.useGPU` stays off.
- Agents are not reactive (Context-POMDP's GAMMA / attentive mode is not ported).
