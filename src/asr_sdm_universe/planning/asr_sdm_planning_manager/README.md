# asr_sdm_planning_manager

High-level planner for the production stack: topological replanning, B-spline
optimization, heading from the path tangent, and trajectory execution.

Stack-wide topics and launch are documented in [`../README.md`](../README.md).
This page covers what this package actually optimizes.

```text
/goal_pose (or waypoints) + odom
  -> TopoReplanFSM / PlanningManager
       global min-snap polynomial
       local B-spline: TopologyPRM → L-BFGS → lowest-jerk pick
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
| `DISTANCE` | `lambda2` | \(\sum (d_{req}(v_i)-d_i)^2\) for \(d_i < d_{req}(v_i)\) | Speed-dependent clearance, see [below](#speed-dependent-safety-distance). \(v_i = (q_{i+1}-q_{i-1})/2\Delta t\). The gradient pushes \(q_i\) out along the normalized ESDF gradient and pulls \(q_{i\pm1}\) together, i.e. slows the trajectory down. Inactive in open space. |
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

The window's duration carries every slowdown earlier retimes put into the
trajectory it was cut from. `optimizeTopoBspline` therefore does not inherit
it: before either phase runs it rescales the knot span so that the candidate
lasts `guide_len / max_vel`, which may shorten as well as lengthen it, and
`retimeForClearance` slows it down afterwards where needed. The fixed leading
and trailing control points are recomputed for the new span, so the segment
keeps the start and end velocity of the window. `topoReplan` records the time
difference as `time_inc`, which delays the global trajectory after the segment by the
same amount; without it the reference jumps where the segment hands over to
the global trajectory, and the next cut bends sharply back onto it.

### Speed-dependent safety distance

Being close to an obstacle is not a violation; being close at speed is. The
`safety` section of `topo_replan.yaml` defines

\[
d_{req}(v) = r + e_0 + k\,|v|, \qquad v_{max}(d) = (d - r - e_0)/k
\]

with `robot_radius` \(r\), `min_margin` \(e_0\) and `time_headway` \(k\)
(`SafetyDistance` in `asr_sdm_trajectory_optimizer/safety_distance.hpp`).
`time_headway: 0` gives back a fixed threshold \(r + e_0\).

| Where | What it does with \(d_{req}\) |
|---|---|
| `BsplineOptimizer::calcDistanceCost` | Hinge at \(d_{req}(v_i)\) instead of a fixed `dist0`. On the centre line of a narrow gap the ESDF gradient vanishes and the cost slows the trajectory instead. |
| `PlanningManager::retimeForClearance` | Times the window from scratch on every call: `NonUniformBspline::resetTime` gives each span the duration that runs it at \(\min(\text{max\_vel}, v_{max}(d))\) (speed, not per axis) and, on a nonholonomic robot, at least the time its tangent needs at `max_yaw_rate` / `max_pitch_rate`. Spans shrink as well as grow, so the trajectory speeds up again where it is clear. `reallocateTime` then stretches what still exceeds `max_acc` or, by sampling, \(v_{max}(d)\). The spans that fix the start state and the junction with the global trajectory are left alone. Runs on every `topoReplan` window, with or without a detour. |
| `PlanningManager::checkTrajCollision` | A point is a violation when \(d < d_{req}(v)\), with half a voxel of slack. A violation that is only "too fast" is repaired by retiming (no topological search). |
| hard clearance \(d_{req}(v_{min})\) | \(v_{min}\) is `manager.min_vel` on a nonholonomic robot. Closer than this no slowdown helps: it is the clearance `TopologyPRM` keeps (`topo_prm.clearance` is overridden), the one `findCollisionRange` uses, and the one behind the emergency stop (`manager.clearance_threshold` is now the arc length to such a point). |

A replan without collision cuts `local_segment_length` again. If the current
local segment reaches further (a topo detour over a grown window), the cut
radius grows in 0.5 m steps, by at most `max_window_extension`, until it
covers that segment, so the detour tail is not dropped.

### Costs outside L-BFGS

These are used by the manager but are not `lambda*` terms:

| Stage | What is minimized |
|---|---|
| Global reference | Closed-form **minimum snap** (`minSnapTraj`) through densified waypoints |
| Candidate pick | `getJerk() * headingRateRatio()`; lowest wins. The ratio is the peak tangent yaw / pitch rate over the matching limit (1.0 if already feasible). |
| Refine timing | `max(checkRatio(), headingRateRatio())`, then duration stretch capped by `max_time_lengthen_ratio` (`refineTraj`, currently not called) |
| Clearance retiming | Per-span durations from scratch for \(\min(\text{max\_vel}, v_{max}(d))\) and the heading rate limits, then stretched for `max_acc` (`retimeForClearance`) |

### Default weights (`topo_replan.yaml`)

| Parameter | Default | Role |
|---|---|---|
| `lambda1` | 10 | Smoothness |
| `lambda2` | 3 | Clearance inside \(d_{req}(v)\) (`safety.*`) |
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
| `DISTANCE` | `lambda2` | ESDF 距离小于随速度变化的 \(d_{req}(v_i)\) 时罚 \((d_{req}(v_i)-d)^2\)，\(v_i=(q_{i+1}-q_{i-1})/2\Delta t\)；梯度既把 \(q_i\) 推离障碍，也把 \(q_{i\pm1}\) 拉近（即减速）；空旷处为 0 |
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
原窗口长，而窗口时长里还带着之前重分配时间加的减速，因此 `optimizeTopoBspline` 不继承窗口
时长，而是把 knot span 缩放到候选总时长为 `guide_len / max_vel`（可长可短），之后由
`retimeForClearance` 按需减速。首尾固定的控制点按新的 knot span 重算，起点和终点速度
保持与原窗口一致。`topoReplan` 把时间差记为 `time_inc`，局部段之后的全局轨迹
整体推迟同样的时间；否则局部段交回全局轨迹的地方参考轨迹会跳变，下一次截取会在那里
急弯回到全局轨迹。

### 随速度变化的安全距离

离得近不算违规，离得近还开得快才算。`topo_replan.yaml` 的 `safety` 段定义
\(d_{req}(v) = r + e_0 + k|v|\)，等价于局部限速 \(v_{max}(d) = (d - r - e_0)/k\)
（`robot_radius`、`min_margin`、`time_headway`；`time_headway: 0` 即退回固定阈值）。

- 优化器 `calcDistanceCost`：铰链阈值从固定 `dist0` 换成 \(d_{req}(v_i)\)；窄缝中线上
  距离梯度接近 0，代价转而压速度。
- 时间重分配 `retimeForClearance`：每次从标称时间重新算。`NonUniformBspline::resetTime`
  让每段按 \(\min(\text{max\_vel}, v_{max}(d))\)（限速度大小，不是分轴）定时长；非完整约束时
  还保证每段转向不超过 `max_yaw_rate` / `max_pitch_rate`。段可长可短，空旷处会重新提速。
  之后 `reallocateTime` 只拉长仍超 `max_acc` 或（因采样）超 \(v_{max}(d)\) 的段。决定起点状态
  和与全局轨迹衔接处的 knot span 不动。每次 `topoReplan` 都会对窗口做一次，无论是否绕障。
- 轨迹检查 `checkTrajCollision`：\(d < d_{req}(v)\)（留半个体素余量）才算违规；只是
  “太快”的违规靠重新分配时间修复，不做拓扑搜索。
- 硬间隙 \(d_{req}(v_{min})\)（非完整约束时 \(v_{min}\) = `manager.min_vel`）：比它更近
  减速也没用。TopologyPRM 采样（覆盖 `topo_prm.clearance`）、`findCollisionRange` 和急停
  都用它；`manager.clearance_threshold` 现在是到这种点的弧长阈值。

无碰撞的重规划仍按 `local_segment_length` 截取。如果当前局部段更长（扩大窗口后的
拓扑绕行），截取半径按 0.5 m 一步加大，最多加 `max_window_extension`，直到覆盖当前
局部段，避免丢掉绕行段的尾部。

空旷主要靠 `lambda1`；密障应加大 `lambda2`/`lambda5`、减小 `lambda1`，
航向限幅权重要低于间隙项，避免把弯抹平穿障。

### L-BFGS 之外

- 全局参考：闭式 **minimum snap**
- 多条拓扑候选：选 `getJerk() * headingRateRatio()` 最小的一条
- 精修：按速度/加速度/航向角速度超限比拉长时间，再优化间隙（`refineTraj`，目前未调用）
- 间隙重分配时间：逐段从头按 \(\min(\text{max\_vel}, v_{max}(d))\) 和航向角速度限制定时长，再按 `max_acc` 拉长
