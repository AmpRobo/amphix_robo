# planning_simulator

Planning simulation stack: map generation, RViz, plus optional robot model, kinematic control, gamepad teleop, planning, and the AmphiX Forge bridge.

[English](#english) · [中文](#中文)

---

<a id="english"></a>

## English

### Build

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to planning_simulator
source install/setup.bash
```

### Launch

```bash
ros2 launch planning_simulator planning_simulator.launch.py
```

By default this starts the random map, RViz, the `asr_sdm` robot model, the kinematic controller, `asr_sdm_log_collector`, and `amphix_forge_bridge`. The model appears at `(-5, 0, 0)`. Gamepad teleop and planning are off. Logs land under `~/log/vehicle/latest`.

List all launch arguments:

```bash
ros2 launch planning_simulator planning_simulator.launch.py --show-args
```

### Launch arguments

| Argument | Values | Default | Role |
|---|---|---|---|
| `robot_model` | installed model package name | `asr_sdm` | Selects the robot model package; must provide `launch/<name>_description.launch.py`. The controller and planners take the number of units and the joint names from its URDF |
| `odom_source` | `auto` / `control` / `vins` | `auto` | Odometry that becomes the `world -> base` transform of the robot model. `auto` follows whichever source published most recently |
| `control` | `enable` / `disable` | `enable` | Starts `asr_sdm_control_manager` (kinematic controller) |
| `teleop` | `enable` / `disable` | `disable` | Starts `asr_sdm_teleop` (joy driver + teleop node) |
| `planning` | `enable` / `disable` | `disable` | Starts `asr_sdm_planning_manager` (topological replanning) |
| `behavior` | `enable` / `disable` | `disable` | With `planning`: `amphix_behavior_planner` sets the speed along the trajectory and asks for detours around agents on the path (`use_detours:=false`: speed only) |
| `log_collector` | `enable` / `disable` | `enable` | Starts `asr_sdm_log_collector` (merged rotating logs under `~/log/vehicle`) |
| `forge_bridge` | `enable` / `disable` | `enable` | Starts `amphix_forge_bridge`: the simulated robot shows up in AmphiX Forge, see below |
| `broker_username`, `broker_password` | text | `forge_bridge` in `config/planning_simulator.yaml` | MQTT login of the bridge |

Common combinations:

```bash
# Default: map + model + controller (drive with robot_cmd)
ros2 launch planning_simulator planning_simulator.launch.py

# Add gamepad teleop
ros2 launch planning_simulator planning_simulator.launch.py teleop:=enable

# Add planning
ros2 launch planning_simulator planning_simulator.launch.py planning:=enable

# Pin the model pose to one source instead of following whoever publishes
ros2 launch planning_simulator planning_simulator.launch.py odom_source:=vins
ros2 launch planning_simulator planning_simulator.launch.py odom_source:=control

# Everything on
ros2 launch planning_simulator planning_simulator.launch.py \
  robot_model:=asr_sdm control:=enable teleop:=enable planning:=enable

# Without the log collector
ros2 launch planning_simulator planning_simulator.launch.py log_collector:=disable

# Without the AmphiX Forge bridge
ros2 launch planning_simulator planning_simulator.launch.py forge_bridge:=disable

# Map and RViz only, no controller (model will not move; may be invisible in RViz if Fixed Frame is world)
ros2 launch planning_simulator planning_simulator.launch.py control:=disable
```

### Simulated robot in AmphiX Forge

The bridge publishes the robot's 3D model and joint angles to an MQTT broker; AmphiX Forge shows it under **Robots → 3D environment** in the same pose as RViz. The arguments of `amphix_forge_bridge.launch.py` work here as well: `broker_url` (default `mqtt://localhost:1883`), `robot_id` (default: the host name), `robot_name`, `topic_prefix`.

The MQTT login is set under `forge_bridge` in `config/planning_simulator.yaml`. On another computer or broker, change it there or pass it as launch arguments; the user name must be the `robot_id` (see `amphix_forge_bridge/README.md`), and the `AMPHIX_FORGE_MQTT_PASSWORD` environment variable works in place of `broker_password`:

```bash
ros2 launch planning_simulator planning_simulator.launch.py broker_username:="$(hostname)" broker_password:=...
```

- Without a reachable broker, or with wrong credentials, the bridge logs a warning and keeps retrying; the simulation is not affected.
- Run one bridge per `robot_id`: two of them disconnect each other in turns. If a bridge already runs on this computer, use `forge_bridge:=disable` or another `robot_id`.
- Forge draws the robot around its own `base_link`, so it does not move through the map there, and joints appear about 0.1 s later than in RViz.

### Parameters and config

Node parameters and topic names live in:

```text
config/planning_simulator.yaml
```

This file documents the topic names used by the launch. Initial pose and controller gains live in `asr_sdm_control_manager/config/asr_sdm_control_manager.yaml`. Restart the launch after editing (this package uses symlink install).

### Topics

| Topic | Description |
|---|---|
| `/control/asr_sdm/robot_cmd` | Input from teleop / planning; drives the kinematic controller |
| `/control/asr_sdm/odom` | Odometry published by the controller; model pose source with `odom_source:=control`. Planning and map sensing also use this topic so a new goal starts from the current robot pose |
| `/localization/video_inertial_navigation_systems/odometry` | VINS odometry; model pose source with `odom_source:=vins` |
| `/control/joint_states` | Joint states for `robot_state_publisher` |
| `/robot/robot_description` | URDF from `robot_state_publisher`. The controller starts once it is there |
| `/control/initial_pose` | RViz 2D Pose Estimate: reset controller pose and drop the current plan |
| `/simulator/planning_simulator/add_static_obstacle` | Click-to-add pillar obstacles (RViz Static Obstacle tool) |

Without a gamepad, publish a RobotCommand (using `vel`) to exercise the controller:

```bash
ros2 topic pub --rate 20 /control/asr_sdm/robot_cmd asr_sdm_control_msgs/msg/RobotCommand \
  "{vel: {linear: {x: 0.50, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.20}}}"
```

### Package conventions

Optional stacks are included by name:

```text
<package>/launch/<package>.launch.py
```

Robot models use:

```text
<robot_model>/launch/<robot_model>_description.launch.py
```

Example: default `asr_sdm` → `asr_sdm/launch/asr_sdm_description.launch.py`.

Responsibilities:

| Package / launch | Responsibility |
|---|---|
| `planning_simulator` | Map, RViz, top-level assemble |
| `asr_sdm` / `asr_sdm_description.launch.py` | URDF and static TF |
| `asr_sdm_control_manager` | Kinematic controller |
| `asr_sdm_teleop` | `joy` + teleop |
| `asr_sdm_planning_manager` | Planning and trajectory server |
| `asr_sdm_log_collector` | Merged rotating logs (`~/log/vehicle`) |
| `amphix_forge_bridge` | Robot state and 3D model for AmphiX Forge (MQTT) |

### Standalone launches (debug)

```bash
ros2 launch asr_sdm asr_sdm_description.launch.py
ros2 launch asr_sdm_control_manager asr_sdm_control_manager.launch.py
ros2 launch asr_sdm_teleop asr_sdm_teleop.launch.py
ros2 launch asr_sdm_planning_manager asr_sdm_planning_manager.launch.py
ros2 launch asr_sdm_log_collector asr_sdm_log_collector.launch.py
```

The controller waits for `/robot/robot_description`, so start the model launch with it; without it the planner checks only the head against the map. The model launch alone does not publish a world-frame pose. The controller’s odom only becomes `world → base` when this package’s `odom_visualization` (`tf45`) is running. For normal use, start `planning_simulator.launch.py`.

---

<a id="中文"></a>

## 中文

### 编译

在工作空间根目录：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to planning_simulator
source install/setup.bash
```

### 启动

```bash
ros2 launch planning_simulator planning_simulator.launch.py
```

默认会启动随机地图、RViz，并加载 `asr_sdm` 机器人模型、运动学控制器、`asr_sdm_log_collector` 和 `amphix_forge_bridge`。模型会显示在 `(-5, 0, 0)`，手柄遥控和规划模块默认关闭。日志写在 `~/log/vehicle/latest`。

查看全部启动参数：

```bash
ros2 launch planning_simulator planning_simulator.launch.py --show-args
```

### 启动参数

| 参数 | 可选值 | 默认 | 作用 |
|---|---|---|---|
| `robot_model` | 已安装的模型包名 | `asr_sdm` | 选择机器人模型包，需提供 `launch/<包名>_description.launch.py`。控制器和规划器从它的 URDF 得到单元数和关节名 |
| `odom_source` | `auto` / `control` / `vins` | `auto` | 选择哪一路里程计作为模型的 `world -> base` 变换来源，`auto` 跟随最近发消息的那一路 |
| `control` | `enable` / `disable` | `enable` | 启动 `asr_sdm_control_manager`（运动学控制器） |
| `teleop` | `enable` / `disable` | `disable` | 启动 `asr_sdm_teleop`（手柄驱动 + teleop 节点） |
| `planning` | `enable` / `disable` | `disable` | 启动 `asr_sdm_planning_manager`（拓扑重规划） |
| `behavior` | `enable` / `disable` | `disable` | 与 `planning` 一起使用：由 `amphix_behavior_planner` 决定沿轨迹的速度，并请求绕开路径上的物体（`use_detours:=false`：只控制速度） |
| `log_collector` | `enable` / `disable` | `enable` | 启动 `asr_sdm_log_collector`（合并滚动日志，目录 `~/log/vehicle`） |
| `forge_bridge` | `enable` / `disable` | `enable` | 启动 `amphix_forge_bridge`：在 AmphiX Forge 中显示仿真机器人，见下文 |
| `broker_username`、`broker_password` | 文本 | `config/planning_simulator.yaml` 的 `forge_bridge` | bridge 的 MQTT 用户名和密码 |

常用组合：

```bash
# 默认：地图 + 模型 + 控制器（可用 robot_cmd 驱动）
ros2 launch planning_simulator planning_simulator.launch.py

# 加手柄遥控
ros2 launch planning_simulator planning_simulator.launch.py teleop:=enable

# 加规划
ros2 launch planning_simulator planning_simulator.launch.py planning:=enable

# 固定用某一路里程计驱动模型，不再自动跟随
ros2 launch planning_simulator planning_simulator.launch.py odom_source:=vins
ros2 launch planning_simulator planning_simulator.launch.py odom_source:=control

# 全开
ros2 launch planning_simulator planning_simulator.launch.py \
  robot_model:=asr_sdm control:=enable teleop:=enable planning:=enable

# 不启动日志采集
ros2 launch planning_simulator planning_simulator.launch.py log_collector:=disable

# 不启动 AmphiX Forge bridge
ros2 launch planning_simulator planning_simulator.launch.py forge_bridge:=disable

# 只看地图和 RViz，不启动控制器（模型不会动，RViz Fixed Frame 为 world 时可能看不见模型）
ros2 launch planning_simulator planning_simulator.launch.py control:=disable
```

### 在 AmphiX Forge 中显示仿真机器人

bridge 把机器人的三维模型和关节角发布到 MQTT broker，AmphiX Forge 在 **Robots → 3D environment** 中以与 RViz 相同的姿态显示它。`amphix_forge_bridge.launch.py` 的参数在这里同样可用：`broker_url`（默认 `mqtt://localhost:1883`）、`robot_id`（默认主机名）、`robot_name`、`topic_prefix`。

MQTT 用户名和密码写在 `config/planning_simulator.yaml` 的 `forge_bridge` 中。换电脑或换 broker 时请在那里修改，或用启动参数传入：用户名必须与 `robot_id` 相同（见 `amphix_forge_bridge/README.md`），密码也可以用环境变量 `AMPHIX_FORGE_MQTT_PASSWORD` 提供：

```bash
ros2 launch planning_simulator planning_simulator.launch.py broker_username:="$(hostname)" broker_password:=...
```

- 连不上 broker 或密码错误时，bridge 只给出警告并持续重试，不影响仿真。
- 同一个 `robot_id` 只能运行一个 bridge，否则两者会轮流把对方踢下线。本机已有 bridge 在运行时，请用 `forge_bridge:=disable` 或换一个 `robot_id`。
- Forge 以机器人自身的 `base_link` 为中心显示，因此机器人不会在地图中移动；关节动作比 RViz 晚约 0.1 秒。

### 参数与配置

节点参数和话题名集中在：

```text
config/planning_simulator.yaml
```

本文件记录 launch 使用的话题名。初始位姿和控制器增益在 `asr_sdm_control_manager/config/asr_sdm_control_manager.yaml`。改完后重新启动 launch（本包用 symlink install）。

### 相关话题

| 话题 | 说明 |
|---|---|
| `/control/asr_sdm/robot_cmd` | 手柄 / 规划侧输入，驱动运动学控制器 |
| `/control/asr_sdm/odom` | 控制器发布的里程计；`odom_source:=control` 时作为模型位姿来源。规划与地图感知也订阅该话题，第二次设目标会从当前机器人位置开始 |
| `/localization/video_inertial_navigation_systems/odometry` | VINS 里程计；`odom_source:=vins` 时作为模型位姿来源 |
| `/control/joint_states` | 控制器发布的关节状态，供给 `robot_state_publisher` |
| `/robot/robot_description` | `robot_state_publisher` 发布的 URDF，收到后控制器才启动 |
| `/control/initial_pose` | RViz 2D Pose Estimate：重置控制器位姿并丢掉当前规划 |
| `/simulator/planning_simulator/add_static_obstacle` | RViz Static Obstacle 工具点击加点柱障碍 |

无手柄时可用 topic 直接发速度测试控制器：

```bash
ros2 topic pub --rate 20 /control/asr_sdm/robot_cmd asr_sdm_control_msgs/msg/RobotCommand \
  "{vel: {linear: {x: 0.50, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.20}}}"
```

### 模块约定

可选栈按「包名等于目录名」约定被 include：

```text
<package>/launch/<package>.launch.py
```

机器人模型额外约定：

```text
<robot_model>/launch/<robot_model>_description.launch.py
```

例如当前默认模型是 `asr_sdm` → `asr_sdm/launch/asr_sdm_description.launch.py`。

责任划分：

| 包 / launch | 负责 |
|---|---|
| `planning_simulator` | 地图、RViz、一键拼装 |
| `asr_sdm` / `asr_sdm_description.launch.py` | URDF 与静态 TF |
| `asr_sdm_control_manager` | 运动学控制器 |
| `asr_sdm_teleop` | `joy` + teleop |
| `asr_sdm_planning_manager` | 规划与轨迹服务 |
| `asr_sdm_log_collector` | 合并滚动日志（`~/log/vehicle`） |
| `amphix_forge_bridge` | 向 AmphiX Forge 提供机器人状态和三维模型（MQTT） |

### 独立启动（调试用）

```bash
ros2 launch asr_sdm asr_sdm_description.launch.py
ros2 launch asr_sdm_control_manager asr_sdm_control_manager.launch.py
ros2 launch asr_sdm_teleop asr_sdm_teleop.launch.py
ros2 launch asr_sdm_planning_manager asr_sdm_planning_manager.launch.py
ros2 launch asr_sdm_log_collector asr_sdm_log_collector.launch.py
```

控制器会等待 `/robot/robot_description`，需要与模型 launch 一起启动；没有它时，规划器只检查头部是否避开地图。模型独立启动时没有世界坐标系下的位姿；控制器提供的 odom 需要配合本包的 `odom_visualization`（`tf45`）才会出现 `world → base`。正常使用请直接启动本包的 `planning_simulator.launch.py`。
