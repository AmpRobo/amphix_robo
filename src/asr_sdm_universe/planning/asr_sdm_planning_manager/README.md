# asr_sdm_planning_manager

High-level planner for the production stack: topological replanning, B-spline
optimization, heading from the path tangent, and trajectory execution.

Stack-wide topics and launch are documented in [`../README.md`](../README.md).
This page covers what this package actually optimizes.

```text
/goal_pose (or waypoints) + odom
  -> TopoReplanFSM / PlanningManager
       global min-snap polynomial
       local B-spline: TopologyPRM → L-BFGS → pick by time and jerk
       refine: stretch duration, re-optimize
       yaw / pitch from the position tangent
  -> /planning/bspline
  -> traj_server (100 Hz)
  -> /control/asr_sdm/robot_cmd

/control/initial_pose (RViz 2D Pose Estimate)
  -> control manager: reset pose
  -> TopoReplanFSM: drop target, WAIT_TARGET
  -> traj_server: stop publishing robot_cmd
```

## Nodes

| Executable | Role |
|---|---|
| `planning_manager_node` | `TopoReplanFSM` + in-process ESDF map |
| `traj_server` | Sample `/planning/bspline` at 100 Hz into `RobotCommand` |

Parameters live in `config/topo_replan.yaml`. The B-spline costs themselves are
implemented in `asr_sdm_trajectory_optimizer`; this package **selects which
terms are on** at each stage.

## Cost functions

`PlanningManager` never evaluates a scalar cost of its own. It calls
`BsplineOptimizer::BsplineOptimizeTraj` with a bit-mask. `combineCost` then
sums the enabled terms: each term multiplies in its own `lambda*` and adds its
gradient onto one shared buffer. Leading and trailing `order` control points stay fixed
unless `ENDPOINT` is set (it is not, in this package).

Weights are `optimization.lambda*` in `topo_replan.yaml`. Limits that the
hinge terms compare against (`max_vel`, `max_acc`, `max_yaw_rate`,
`max_pitch_rate`, `min_vel`) come from `manager.*`.

### Terms the optimizer can evaluate

| Flag | Weight | Formula (on control points \(q_i\)) | When it is nonzero |
|---|---|---|---|
| `SMOOTHNESS` | `lambda1` | \(\sum \|q_{i+3}-3q_{i+2}+3q_{i+1}-q_i\|^2\) | Always, on the free polygon. This is discrete jerk, not physical \(\mathrm{m/s}^3\). |
| `DISTANCE` | `lambda2` | \(\sum (d_i-d_0)^2\) for \(d_i < d_0\) | ESDF clearance below `dist0`. Gradient is the normalized ESDF gradient. Inactive in open space. |
| `FEASIBILITY` | `lambda3` | Per-axis hinge on \(\|v\|^2>v_{\max}^2\) and \(\|a\|^2>a_{\max}^2\) | Overspeed / over-acceleration after the knot span \(\Delta t\) is fixed. |
| `GUIDE` | `lambda5` | \(\sum \|q_i-g_i\|^2\) | Interior points vs. the TopologyPRM guide polyline. |
| `WAYPOINTS` | `lambda7` | \(\|(q_k+4q_{k+1}+q_{k+2})/6 - w\|^2\) | 1-D yaw/pitch fit: the cubic B-spline value at knot \(k\) vs. a sampled angle. |
| `NONHOLONOMIC` | `lambda_yaw_rate`, `lambda_pitch_rate`, `lambda_min_vel` | Saturated hinges, see below | Only if `manager.nonholonomic` is true **and** the spline is 3-D (position). |

`ENDPOINT` (`lambda4`), visibility (`lambda6`) and acc-smoothness (`lambda8`)
are still declared on the node but **not combined**. `heading_planner.lambda*`
in the same yaml is leftover; `planHeading` does not read it.

### Nonholonomic hinges

Body \(+x\) is the trajectory tangent, with the same `R = Rz(yaw)·Ry(pitch)`
convention as `asr_sdm_control_manager`. Angles are read from velocity control
points \(v_i=(q_{i+1}-q_i)/\Delta t\):

\[
\psi=\mathrm{atan2}(v_y,v_x),\qquad
\theta=\mathrm{atan2}(-v_z,\sqrt{v_x^2+v_y^2}).
\]

Yaw rate and pitch rate use the same one-sided penalty on
\(\omega=(\alpha_{i+1}-\alpha_i)/\Delta t\) (yaw wrapped to \((-\pi,\pi]\)).
Both are evaluated in one pass (`calcHeadingRateCost`): each \(v_i\) yields
\(\psi\) and \(\theta\) once, and the term comes back already weighted by
`lambda_yaw_rate` and `lambda_pitch_rate`:

\[
e=\lvert\omega\rvert/\omega_{\max}-1,\qquad
c=\frac{e^2}{1+e^2}\quad(\lvert\omega\rvert>\omega_{\max}).
\]

The map \(e^2/(1+e^2)\) saturates so a large initial violation does not blow
up the L-BFGS step. `lambda_min_vel` is the matching *under*-limit hinge on
\(\|v\|<\texttt{min\_vel}\), so the tangent (and therefore the heading) stays
well defined. A vanishing velocity is skipped rather than penalized.

### Composite phases

```text
GUIDE_PHASE                = SMOOTHNESS | GUIDE
NORMAL_PHASE               = SMOOTHNESS | DISTANCE | FEASIBILITY
NONHOLONOMIC_PHASE         = NORMAL_PHASE | NONHOLONOMIC
```

| Stage | Code | Mask | Solver budget |
|---|---|---|---|
| Topo candidate, phase 1 | `optimizeTopoBspline` | `topoGuideCostFunction()` | `max_iteration_num1` / `max_iteration_time1` |
| Topo candidate, phase 2 | `optimizeTopoBspline` | `localCostFunction()` | `max_iteration_num2` / `max_iteration_time2` |
| Refine (collision or not) | `refineTraj` | `localCostFunction()` | same as phase 2 |
| Yaw / pitch fit | `fitAngleBspline` | `SMOOTHNESS \| WAYPOINTS` | same as phase 2 |

`topoGuideCostFunction()` is always `GUIDE_PHASE`.
`localCostFunction()` is `NONHOLONOMIC_PHASE` when `manager.nonholonomic` is
true, otherwise `NORMAL_PHASE`.

Phase 1 starts from the *colliding* local segment. `lambda5` has to outweigh
`lambda1` there, or the polygon never reaches the detour homotopy. Phase 1
carries no heading hinges; phase 2 adds them together with clearance and
feasibility.

A detour is longer than the window it replaces but inherits that window's
duration, which saturates the heading hinges. `optimizeTopoBspline` therefore
stretches the knot span by `guide_len / (max_vel · duration)`, capped at
`max_time_lengthen_ratio`, before either phase runs. The fixed leading and
trailing control points are recomputed for the new span, so the segment keeps
the start and end velocity of the window. `topoReplan` records the extra time
as `time_inc`, which delays the global trajectory after the segment by the
same amount; without it the reference jumps where the segment hands over to
the global trajectory, and the next cut bends sharply back onto it.

A replan without collision cuts `local_segment_length` again. If the current
local segment reaches further (a topo detour over a grown window), the cut
radius grows in 0.5 m steps, by at most `max_window_extension`, until it
covers that segment, so the detour tail is not dropped.

The collision check of the current trajectory, which triggers those replans,
stops at the ESDF update box (`ESDFMap::getLocalUpdateBox`) shrunk by
`manager.map_margin`: beyond it the distances are left over from earlier
updates, or missing. The replanning window itself may still reach past the box.
Stopping its growth there was tried and made things worse: a collision is
first found near the window end, so the window must grow past the obstacle to
go around it, and a window held inside the box ended in the obstacle and
replanned without end.

### Costs outside L-BFGS

These are used by the manager but are not `lambda*` terms:

| Stage | What is minimized |
|---|---|
| Global reference | Closed-form **minimum snap** (`minSnapTraj`) through densified waypoints |
| Candidate pick | `(w_time * duration + w_smooth * getJerk()) * headingRateRatio()` with the weights `hermite.w_time` and `hermite.w_smooth`; lowest wins (`candidate_rating.hpp`). The time has to be in it: the integral of the squared jerk falls with the fifth power of the duration, so by the jerk alone a slow loop beats the direct way. The ratio is the peak tangent yaw / pitch rate over the matching limit (1.0 if already feasible). Candidates that still collide with the map come last, those too close to an agent of a detour before them. |
| Refine timing | `max(checkRatio(), headingRateRatio())`, then duration stretch capped by `max_time_lengthen_ratio` |

### Default weights (`topo_replan.yaml`)

| Parameter | Default | Role |
|---|---|---|
| `lambda1` | 10 | Smoothness |
| `lambda2` | 3 | Clearance inside `dist0` (0.3 m) |
| `lambda3` | 1 | Residual vel/acc after time stretch |
| `lambda4` | 0.001 | Unused (`ENDPOINT`) |
| `lambda5` | 1.5 | Guide pull in phase 1 |
| `lambda6` | 10 | Unused (visibility) |
| `lambda7` | 20 | Heading waypoint fit |
| `lambda_yaw_rate` | 15 | Yaw-rate hinge |
| `lambda_pitch_rate` | 15 | Pitch-rate hinge |
| `lambda_min_vel` | 0.1 | Minimum forward speed |

Open space: `DISTANCE` is ~0, so `lambda1` dominates how fast the polygon
straightens. Dense obstacles: raise `lambda2` / `lambda5` and drop `lambda1`,
or smoothness and a weak guide will cut the homotopy through a gap. Heading
rate weights should stay below clearance in clutter; otherwise the solver
flattens a tight turn back into the obstacle (time stretch in refine is what
actually lowers \(\omega\)).

## Hermite space-time optimizer (experimental)

With `manager.use_hermite_optimizer: true`, each topological candidate is
optimized by `HermiteOptimizer` (`asr_sdm_trajectory_optimizer`) instead of
the two B-spline phases. Following MIGHTY (Kondo et al., 2025), the trajectory
is a quintic Hermite spline. Each knot's position, velocity and acceleration,
and each segment's duration, are decision variables, and a single L-BFGS solve
optimizes them together:

- The window's start state (robot at `start_t`) and end state (global
  trajectory where the window ends) are knot states, imposed exactly.
- `w_time · ΣT` and the velocity, acceleration and yaw/pitch-rate hinges trade
  off in the same solve, so the solver slows down for tight turns by itself.
  It uses no knot-span stretch and no refinement pass.
- The yaw and pitch rates are computed in closed form from \(v\) and \(a\) on
  samples inside each segment, not from finite differences of control points.
- Each candidate is converted back to a uniform cubic B-spline
  (`hermiteToBspline`), so candidate selection, `traj_server` and the rest of
  the stack do not change. `time_inc` may now be negative when the solver
  speeds up.

Weights are under `hermite.*` in `topo_replan.yaml`. Every penalty is
normalized by its own limit, so the weights are dimensionless. If a window
gives no valid initial guess, the B-spline path runs instead.

The solver uses a backtracking Armijo line search and restarts from its best
iterate when the line search gives up (`hermite.line_search`,
`hermite.max_restarts`). The ESDF is trilinear, so its gradient jumps at voxel
faces, and the map thread can update it mid-solve. With the default
More-Thuente search, the planner often stopped after a few iterations,
leaving trajectories near obstacles that triggered replan after replan.

It stops once the cost has fallen by less than `hermite.stop_delta` (relative)
over `hermite.stop_past` iterations. Clearance queries that land in a voxel
farther than `dist0 + res·√3` from any obstacle skip the trilinear lookup,
since the hinge is zero there; distance queries were most of the time spent in
each cost evaluation. The shortcut relies on the ESDF being a distance field,
which holds inside its local update range but not at its edge, where stale and
unset voxels sit next to fresh ones.

## The body behind the head

The trajectory is the way of the head, and `manager.clearance_threshold` keeps only the head clear of
the map. The units behind leave its track in turns: the tail swings out, by up to a decimetre in the
tight ones. With `body.check: true` (default) the planner calculates from the joint angles
(`/control/joint_states`) where they go ([`asr_sdm_body_model`](../asr_sdm_body_model/)) and checks
the axis of the body, too (`body_clearance.hpp`). Which joints there are comes from
`/robot/robot_description`; until it is there, only the head is checked:

- **The trajectory being followed**, at 20 Hz, as far as the map is known. Where the body would come
  closer to the inflated map than `body.clearance`, the trajectory is optimized again and moved aside
  there: the place counts as an obstacle that the head has to stay out of by as much as the body is
  short of. If there is no room for that, the trajectory stays, and it is tried again after a second.
- **Contact** (`body.stop_clearance`) within 0.3 m is an emergency stop, as for the head.
- **Topological candidates** that keep the body clear are preferred.
- **Detours around agents** are moved aside in the same way. One that brings the body into the
  inflated map is refused.

The clearance of the head already covers the tail in turns at full speed, so this is for the tight
ones: in 30 simulated drives through dense forests the trajectory had to be moved aside once.

A body that already lies closer to an obstacle than that may stay as close, so that the robot can
leave. Without joint states only the head is checked, as before; the log says so.

## Speed from the behavior planner

With `use_behavior_planner:=true` (parameter `behavior.enable`, default false), the launch file also
starts `amphix_behavior_planner`, and its `VelocityCommand` sets the speed along the trajectory:

- `planning_manager_node` publishes `/planning/reference_path` (latched), the path to the goal
  with its detours around obstacles, whenever that path changes shape. Each pose is stamped with
  when the trajectory gets there at its own speed, counted from the stamp of the path. From that the
  behavior planner knows how fast the robot can be where: the trajectory is slow at both ends and
  in turns, and no command makes it faster.
- `traj_server` samples the B-spline on a trajectory clock `T` instead of the wall time, with
  `dT/dt = rate = min(1, target_speed / |v_ref|)`, ramped by `behavior.max_acceleration` and
  `behavior.max_deceleration`. The path is unchanged, and the robot is never faster than the
  trajectory. Logic in `trajectory_clock.hpp`.
- `traj_server` publishes `T` on `/planning/trajectory_clock`, and the planner uses it wherever it
  asks how far the trajectory has got. On the wall time it would replan from ahead of a robot that
  was held back. `Bspline.start_time` is on this clock.

| `VelocityCommand.mode` | `traj_server` |
|---|---|
| `POMDP` | Limit to `target_speed` |
| `EMERGENCY_STOP` | Zero twist at once, `trajectory_flag` EMPTY so the controller does not close its position error; held until a target speed above 0.02 m/s |
| `GOAL_REACHED` | Trajectory at its own speed, so that it reaches its end |
| Others, or no command for `behavior.command_timeout` | Brake to a stop |

A command carries the stamp of the path it was decided on. A speed decided on a path more than
`command_timeout` behind the current one brakes to a stop; `GOAL_REACHED` counts only for the
current path.

### Detours around agents

With `use_detours:=true` (default) the behavior planner also asks for detours around agents on the
path, standing or moving (`/planning/detour_request`).

The request lists the sides that are worth it, best first (`DetourRequest.options`). They are tried in
turn, for up to 0.3 s, until one can be driven. For each, `planDetour`

1. optimizes the requested shape from the current state to where it rejoins the trajectory. The
   agents are spheres that count as obstacles; the map counts as usual. A moving agent has one for
   each place it takes while the robot passes. It starts at the speed
   really driven: a robot that is held back can turn more tightly.
2. refuses it when the result comes closer to an agent than its keep-out radius, collides with the
   map, also with the [body](#the-body-behind-the-head), turns more than
   `behavior.detour.max_heading_rate_ratio` times too fast, or is more than
   `behavior.detour.max_length_ratio` times as long as the shape asked for (`detour_check.hpp`). That
   side is then closed for `behavior.detour.closed_time`. With every side refused, the trajectory
   stays as it is and the robot stops behind the agent.
3. otherwise makes it the local trajectory and publishes the new reference path. `traj_server` keeps
   the speed across the change.

The length is checked because the optimizer may lose the shape. It starts at the speed the robot has,
on a first segment of about 1 m, too long to brake in and turn. Where the shape bends more sharply
than that allows, it lets go of it, passes the agent on the side the robot is heading for, and comes
back in a loop, which takes 35 to 50 s instead of 22 to 25 s. With `manager.max_yaw_rate` and
`max_pitch_rate` at 0.3 rad/s that happened in 4 of 71 simulated runs without this check, and in none
of the same 71 with it. The robot touched the agent in 22 of them either way (most of them were chosen
to be hard): a loop keeps clear of it.

`/planning/reference_corridor` (5 Hz) tells the behavior planner how far the path can be moved to
each side: up to an obstacle or the edge of the known map, and at most `corridor_half_width` /
`corridor_half_height` from the path without detours, so that detours do not add up. It also tells
where that path is (`nominal_left`, `nominal_up`): the next detour starts over from there. It is empty
until the map has been updated once. A point cloud without any point does not update it.

A replan around an obstacle keeps clear of the agents of the last detour, too, until the robot has
passed them or a moving one has left (`keep_out_until`, `keep_out.hpp`).

The planner's own emergency stop, for a trajectory about to hit a mapped obstacle, still drops the
goal. Agents that also show up in the point cloud are obstacles to it as well.

## Launch

```bash
ros2 launch asr_sdm_planning_manager asr_sdm_planning_manager.launch.py
```

---

<a id="中文"></a>

## 中文：代价函数

`PlanningManager` 自己不算标量代价，只给 `BsplineOptimizer` 传位掩码。
权重在 `config/topo_replan.yaml` 的 `optimization.lambda*`，限幅在 `manager.*`。

### 位置 B 样条（L-BFGS）

| 项 | 权重 | 含义 |
|---|---|---|
| `SMOOTHNESS` | `lambda1` | 控制点离散 jerk \(\|q_{i+3}-3q_{i+2}+3q_{i+1}-q_i\|^2\) |
| `DISTANCE` | `lambda2` | ESDF 距离小于 `dist0` 时罚 \((d-d_0)^2\)；空旷处为 0 |
| `FEASIBILITY` | `lambda3` | 分轴速度/加速度超 `max_vel` / `max_acc` 的二次铰链 |
| `GUIDE` | `lambda5` | 控制点贴 TopologyPRM 引导折线 |
| `WAYPOINTS` | `lambda7` | 1 维 yaw/pitch 样条贴采样角 |
| `NONHOLONOMIC` | `lambda_yaw_rate` / `lambda_pitch_rate` / `lambda_min_vel` | 切向偏航/俯仰角速度超限、前向速度过低；\(e^2/(1+e^2)\) 饱和铰链。偏航与俯仰在同一次循环里算（`calcHeadingRateCost`），每个 \(v_i\) 只求一次航向 |

`ENDPOINT`（`lambda4`）、可见性（`lambda6`）、`lambda8` 以及
`heading_planner.lambda*` **未接入**。

非完整项只在 `manager.nonholonomic` 且样条为 3 维位置时生效。机体系 \(+x\)
等于轨迹切向（`R = Rz(yaw)·Ry(pitch)`），角速度在固定 \(\Delta t\) 上计算。
优化器**不改时长**；绕障段先经 `refineTraj` 按 `max_time_lengthen_ratio` 拉长时间，
再跑第二阶段。

### 何时打开哪几项

| 阶段 | 掩码 |
|---|---|
| 拓扑候选第一阶段 | `GUIDE_PHASE` = 平滑 + 引导 |
| 拓扑候选第二阶段、精修 | `NONHOLONOMIC_PHASE`（默认）= 平滑 + 距离 + 可行性 + 非完整 |
| 航向拟合 | 平滑 + 路点 |

第一阶段初值仍在碰撞段上。`lambda5` 必须压过 `lambda1`，否则到不了绕障同伦。
第一阶段不带偏航/俯仰铰链，它们在第二阶段与距离、可行性一起加入。绕障段比
原窗口长却继承原时长，铰链会饱和，因此 `optimizeTopoBspline` 会按
`guide_len / (max_vel · duration)` 拉长 knot span（不超过
`max_time_lengthen_ratio`）。首尾固定的控制点按新的 knot span 重算，起点和终点速度
保持与原窗口一致。`topoReplan` 把多出的时间记为 `time_inc`，局部段之后的全局轨迹
整体推迟同样的时间；否则局部段交回全局轨迹的地方参考轨迹会跳变，下一次截取会在那里
急弯回到全局轨迹。

无碰撞的重规划仍按 `local_segment_length` 截取。如果当前局部段更长（扩大窗口后的
拓扑绕行），截取半径按 0.5 m 一步加大，最多加 `max_window_extension`，直到覆盖当前
局部段，避免丢掉绕行段的尾部。

触发重规划的当前轨迹碰撞检查只到 ESDF 更新框（`ESDFMap::getLocalUpdateBox`）向内收缩
`manager.map_margin` 后的范围为止：框外的距离是早先更新留下的值，或未赋值。重规划窗口
本身仍可超出更新框。曾尝试让窗口扩展也止于更新框，结果更差：碰撞总是先在窗口末端附近
被发现，窗口必须越过障碍才能绕行，被限制在框内的窗口末端落在障碍里，于是不停重规划。

空旷主要靠 `lambda1`；密障应加大 `lambda2`/`lambda5`、减小 `lambda1`，
航向限幅权重要低于间隙项，避免把弯抹平穿障。

### Hermite 时空优化（实验）

`manager.use_hermite_optimizer: true` 时，拓扑候选改由 `HermiteOptimizer`
一次 L-BFGS 求解，替代 B 样条的两阶段。参考 MIGHTY：轨迹是五次 Hermite 样条，
每个 knot 的位置、速度、加速度和每段时长都是决策变量，几何与时间联合优化。
窗口起点（`start_t` 处机器人状态）和终点（全局轨迹在窗口末端的状态）直接作为
knot 状态精确固定。偏航/俯仰角速度在段内采样点上由 \(v, a\) 解析计算，并与
`w_time · ΣT` 在同一个问题里权衡，因此不再需要拉长 knot span 或精修。结果转回均匀
三次 B 样条（`hermiteToBspline`），候选选择、`traj_server` 等下游不变；
`time_inc` 可能为负。权重在 `hermite.*`，各罚项都按自身限幅归一化。
求解器默认用 Armijo 回溯 line search，line search 失败时从当前最优点重启
（`hermite.line_search` / `hermite.max_restarts`）：ESDF 是三线性插值，梯度在体素面上
跳变，而且地图线程可能在求解中途更新它；用默认的 More-Thuente 时求解常在几次迭代后
就停下，留下贴近障碍的轨迹，导致反复重规划。
代价在 `hermite.stop_past` 次迭代内的相对下降小于 `hermite.stop_delta` 时停止。
采样点所在体素离障碍物超过 `dist0 + res·√3` 时，间距罚项必为 0，直接跳过三线性
插值；距离查询原本占每次代价求值的大部分时间。这个判断依赖 ESDF 是合法的距离场：在
局部更新范围内成立，在范围边缘不成立，那里过期或未赋值的体素与新体素相邻。

### L-BFGS 之外

- 全局参考：闭式 **minimum snap**
- 多条拓扑候选：选 `(w_time * 时长 + w_smooth * getJerk()) * headingRateRatio()` 最小的一条
  （`candidate_rating.hpp`，权重取 `hermite.w_time`、`hermite.w_smooth`）。必须计入时长：jerk 平方积分
  随时长的五次方下降，只看 jerk 时，缓慢绕圈的轨迹会胜过直接的轨迹。优化后仍与地图碰撞的排最后，
  离绕行物体过近的排在它们之前
- 精修：按速度/加速度/航向角速度超限比拉长时间，再优化间隙

## 中文：头部后面的机身

轨迹是头部的路径，`manager.clearance_threshold` 只保证头部避开地图障碍。后面的单元在转弯时会离开头部
的轨迹：机尾向外甩，急弯处可达 0.1 m。`body.check: true`（默认）时，规划器用关节角
（`/control/joint_states`）推算机身的位置（[`asr_sdm_body_model`](../asr_sdm_body_model/)），并检查
机身轴线（`body_clearance.hpp`）。关节由 `/robot/robot_description` 得出，收到之前只检查头部：

- **正在执行的轨迹**：20 Hz，检查到已知地图的边缘。机身离膨胀后地图的距离会小于 `body.clearance` 时，
  重新优化轨迹，让头部在该处多让出机身所缺的距离。没有空间时保持原轨迹，1 秒后再试。
- **接触**（`body.stop_clearance`）：前方 0.3 m 内会发生时急停，与头部的处理相同。
- **拓扑候选轨迹**：优先选机身不碰地图的。
- **绕行物体的轨迹**：同样会让出空间；机身会进入膨胀后地图的绕行被否决。

全速转弯时，头部的间距已经能盖住机尾外甩，所以这项检查针对的是急弯：在密集障碍物地图中仿真 30 次，
只有 1 次需要让开。

机身已经离障碍更近时，允许保持该距离，否则机器人无法离开。没有关节角时只检查头部，与原来相同，日志会
提示。

## 中文：由行为规划器决定速度

`use_behavior_planner:=true`（参数 `behavior.enable`，默认 false）时，launch 同时启动
`amphix_behavior_planner`，由它的 `VelocityCommand` 决定沿轨迹的速度：

- `planning_manager_node` 在路径形状变化时发布 `/planning/reference_path`（latched）：到终点的
  完整路径，含绕障段。每个点的时间戳是轨迹按原速到达该点的时刻，从路径的时间戳算起。行为规划器
  由此得知机器人在各处最快能有多快：轨迹在起点、终点和转弯处较慢，指令不能让它更快。
- `traj_server` 按轨迹时钟 `T` 而不是墙钟采样 B-spline，
  `dT/dt = rate = min(1, target_speed / |v_ref|)`，变化率受 `behavior.max_acceleration` /
  `behavior.max_deceleration` 限制。路径不变，也不会比原轨迹更快。逻辑在 `trajectory_clock.hpp`。
- `traj_server` 把 `T` 发布到 `/planning/trajectory_clock`，规划器判断轨迹执行到哪里时都用它；
  若用墙钟，减速后会从机器人前方开始重规划。`Bspline.start_time` 也在这个时钟上。

| `VelocityCommand.mode` | `traj_server` |
|---|---|
| `POMDP` | 限速到 `target_speed` |
| `EMERGENCY_STOP` | 立即零速，`trajectory_flag` 置 EMPTY，避免控制器继续消除位置误差；目标速度超过 0.02 m/s 才解除 |
| `GOAL_REACHED` | 按轨迹原速走完，否则到不了终点 |
| 其他，或超过 `behavior.command_timeout` 没有指令 | 减速停车 |

指令带有其所依据路径的时间戳。所依据的路径比当前路径落后超过 `command_timeout` 时减速停车；
`GOAL_REACHED` 只对当前路径有效。

### 绕行物体

`use_detours:=true`（默认）时，行为规划器还会请求绕开路径上静止或移动的物体
（`/planning/detour_request`）。请求按优劣列出所有值得走的侧（`DetourRequest.options`），依次尝试，
最多 0.3 s，直到有一条能走。对每一条，`planDetour`：

1. 从当前状态到重新汇入轨迹处，对请求的形状做优化。物体作为球形障碍，地图障碍照常计算；移动物体在
   机器人经过期间占据的每个位置各有一个球。起点用实际速度：被减速的机器人可以转得更急。
2. 结果若进入物体的禁入半径、与地图碰撞（包括机身）、角速度超过限值的
   `behavior.detour.max_heading_rate_ratio` 倍，或长度超过所请求形状的
   `behavior.detour.max_length_ratio` 倍（`detour_check.hpp`），则否决，该侧关闭
   `behavior.detour.closed_time` 秒。所有侧都被否决时轨迹不变，机器人停在物体后面。
3. 否则成为新的局部轨迹，并发布新的参考路径；`traj_server` 切换时保持实际速度。

检查长度是因为优化器可能丢掉所请求的形状：起点速度固定，第一段约 1 m 长，来不及先刹车再急转。
形状弯得太急时，它会从车头朝向的一侧绕过物体，再兜一个大圈回来，用时 35–50 s，而不是 22–25 s。
`manager.max_yaw_rate` 和 `max_pitch_rate` 为 0.3 rad/s 时，不做这项检查的 71 次仿真中出现 4 次，
加上后同样的 71 个场景中没有出现。两种情况下都有 22 次碰到物体
（多数是专门挑的困难场景）：大圈本身不会碰到物体。

`/planning/reference_corridor`（5 Hz）告诉行为规划器路径可向各侧移动多远：到障碍或已知地图边缘为止，
且离"不含绕行的路径"不超过 `corridor_half_width` / `corridor_half_height`，避免多次绕行累积偏离。
它还给出该路径的位置（`nominal_left`、`nominal_up`），下一次绕行从那里重新算起。
地图首次更新前为空；没有任何点的点云不会更新地图。

绕开地图障碍的重规划也会避开上一次绕行的物体，直到机器人已经过，或移动物体已离开
（`keep_out_until`，`keep_out.hpp`）。

规划器自身的急停（轨迹即将撞上地图障碍）仍会丢弃目标；如果点云里包含动态物体，它们对规划器
同样是障碍。
