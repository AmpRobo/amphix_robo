# amphix_forge_bridge

Publishes the robot's ROS 2 state to an MQTT broker for
[AmphiX Forge](https://github.com/AmpRobo/amphix_forge) and carries its commands back.
AmphiX Forge does not need ROS 2: it connects to the same broker, and every robot announced
there shows up in its robot list by itself, with presence and last known state.

```text
                                MQTT broker
 AmphiX Forge   ◄──────────►  (on the robot, a server  ◄──────────►  amphix_forge_bridge ◄── /control/joint_states
 (desktop / web)  subscribe     or the cloud)            publish        (rclcpp node)       ◄── /robot_description
                  command                                 retained                          ◄── /battery_state, /amphix_forge/mode
                                                          info/status/state                 ──► /amphix_forge/command, /amphix_forge/estop
 Add broker > Scan ─── udp/47800 (LAN only: "which broker do you use?") ──►
```

Both sides connect **outbound** to the broker, so a robot behind NAT or on mobile data is
reachable as long as both can reach the broker.

## Topics

Under `<topic_prefix>/robots/<robot_id>/` (default prefix `amphix/v1`):

| Topic | Flags | Contents |
| --- | --- | --- |
| `info` | retained, QoS 1 | Name, model, joint names and limits, telemetry rate, ROS distro / domain |
| `status` | retained, QoS 1 | `{"online": true}`; the broker publishes `{"online": false}` (last will) if the bridge drops off, and the bridge does on clean shutdown |
| `state` | retained, QoS 1 | Last known mode / battery / temperature: on change, at least every 30 s |
| `telemetry` | QoS 0 | Joints, battery, temperature, mode at `telemetry_rate` (20 Hz), **only while an app is watching** |
| `cloud` | QoS 0 | Binary point cloud around the robot (`AXPC` header + int16 mm x/y/z in `base_frame`), cropped to `cloud_range` and voxel-filtered, at most `cloud_rate`, only while watched |
| `objects` | QoS 0 | Recognised objects in `base_frame`: `{"t", "frame", "objects": [{"id"?, "label", "confidence", "x", "y", "z", "yaw", "size": [l, w, h], "shape", "speed"?}]}`, nearest first, at most `objects_rate`, only while watched |
| `watch` | QoS 0 | App heartbeat (every 2 s) that keeps telemetry flowing for 6 s |
| `command` | QoS 1 | `{"id", "reply_to", "command": {"type"}}` from the app. Retained commands are ignored |
| `result/<client>` | QoS 1 | `{"id", "ok", "message"?}` reply to that app |

Retained topics give the app the robot's last known details the moment it connects, even
while the robot is offline. The full layout is documented in
[`include/amphix_forge_bridge/protocol.hpp`](include/amphix_forge_bridge/protocol.hpp).

## Broker setup

**Broker on the robot** (simplest, LAN use): `rosdep install` installs `mosquitto` as a
dependency of this package. Then:

```bash
sudo cp config/mosquitto/amphix_forge.conf /etc/mosquitto/conf.d/
sudo cp config/mosquitto/amphix_forge.acl /etc/mosquitto/
# one user per robot, named like its robot_id (default: the host name), and one for the app
sudo mosquitto_passwd -c /etc/mosquitto/amphix_forge.passwd "$(hostname)"
sudo mosquitto_passwd /etc/mosquitto/amphix_forge.passwd forge
sudo chown mosquitto: /etc/mosquitto/amphix_forge.passwd
sudo systemctl restart mosquitto
sudo ufw allow 1883/tcp && sudo ufw allow 47800/udp   # if ufw is enabled
```

**Shared broker** (several robots, remote access): run mosquitto (or any MQTT 3.1.1 broker)
on a server reachable by robots and operators, with the same ACL file and the TLS listener
from `amphix_forge.conf`, and set `broker_url: "mqtts://broker.example.com:8883"` on every
robot. LAN discovery still works and points the app at that broker.

The ACL lets each robot write only below its own `robots/<robot_id>/`, and the `forge` user
read everything and send commands. Without a password file (`allow_anonymous true`) anyone who
reaches the broker can command the robots.

## Build and run

```bash
rosdep install --from-paths src --ignore-src -y     # libmosquitto-dev, mosquitto, jsoncpp, ...
colcon build --packages-select amphix_forge_bridge
source install/setup.bash
ros2 launch amphix_forge_bridge amphix_forge_bridge.launch.py broker_username:="$(hostname)" broker_password:=...
# a shared broker instead of the local one:
ros2 launch amphix_forge_bridge amphix_forge_bridge.launch.py broker_url:=mqtts://broker.example.com:8883 ...
```

Launch arguments `broker_url`, `broker_username`, `robot_id`, `robot_name` and `topic_prefix`
override the parameter file when given; `broker_password` is passed as the
`AMPHIX_FORGE_MQTT_PASSWORD` environment variable (used when the `broker_password` parameter is
empty). The bridge keeps retrying until the broker is reachable, and reconnects by itself.

Then in AmphiX Forge: **Robots → Add broker**. The scan lists robots on the LAN with the broker
they use; pick one (or type the broker address), enter the `forge` credentials, and the
broker's robots appear in the list. **Connect** starts a robot's telemetry stream.

## What the app sees

| App field | Source |
| --- | --- |
| Joints | `joint_state_topic` (`sensor_msgs/JointState`), all joints in message order, or `joint_names` |
| Joint limits / units | `robot_description_topic` (URDF): revolute in degrees, continuous wrapped to ±180°, prismatic in mm; unknown joints ±180 |
| Battery | `battery_topic` (`sensor_msgs/BatteryState.percentage`) |
| Temperature | `temperature_topic` (`sensor_msgs/Temperature`), else the hottest `/sys/class/thermal` zone ("CPU temp") |
| Mode | `mode_topic` (`std_msgs/String`: `idle` / `running` / `homing` / `estop`) while it publishes at least every 3 s; otherwise tracked by the bridge from the commands it forwarded |
| 3D point cloud | `cloud_topic` (`sensor_msgs/PointCloud2`, default the RealSense `/camera/camera/depth/color/points`), transformed to `base_frame` via tf |
| Recognised objects | `objects_topic` (`autoware_perception_msgs/DetectedObjects`) or `tracked_objects_topic` (`TrackedObjects`, adds ids): most likely class and its probability, centre, yaw, size (polygons by their footprint's extent), speed when known |

Values older than 2 s (joints), 6 s (temperature) or 10 s (battery) are sent as "no data".

## What the app sends

Each button press is published as `std_msgs/String` on `command_topic`
(`/amphix_forge/command`): `home`, `run`, `stop` or `estop`. In addition `estop_topic`
(`/amphix_forge/estop`, `std_msgs/Bool`, transient local) goes `true` on `estop` and back to
`false` on `home`. The bridge enforces the same rule as the app's simulator: `run` is refused
while the e-stop is latched. An `ok` reply means the command was published on ROS, not that the
robot carried it out.

The bridge does **not** drive the actuators itself. Subscribe to these topics in the control
stack (e.g. `asr_sdm_control_manager`) to act on them, and publish `/amphix_forge/mode` so the
app shows the real state.

## Parameters

See [`config/amphix_forge_bridge.yaml`](config/amphix_forge_bridge.yaml).

## Code and tests

C++17. Besides `rclcpp`, `std_msgs`, `sensor_msgs`, `tf2_ros` and `autoware_perception_msgs` it uses libmosquitto (MQTT client, its
own network thread with automatic reconnects), JsonCpp and TinyXML2 (URDF).

| Source | Contents |
| --- | --- |
| `include/amphix_forge_bridge/protocol.hpp` | Topic layout, messages, URDF parsing, unit conversion, mode rules, point cloud filtering / encoding |
| `include/amphix_forge_bridge/mqtt_link.hpp` | libmosquitto wrapper: last will, reconnects, thread-safe publish |
| `include/amphix_forge_bridge/discovery.hpp` | UDP discovery responder |
| `src/bridge_node.cpp` | The ROS 2 node |

```bash
colcon test --packages-select amphix_forge_bridge && colcon test-result --verbose
```

`test_protocol` and `test_discovery` need nothing else; `test_mqtt_link` starts a private
mosquitto on a free port (skipped when mosquitto is not installed).
