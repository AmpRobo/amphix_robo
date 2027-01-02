# amphix_forge_bridge

Publishes the robot's ROS 2 state to an MQTT broker for
[AmphiX Forge](https://github.com/AmpRobo/amphix_forge) and carries its commands back.
AmphiX Forge does not need ROS 2: it connects to the same broker, and every robot announced
there shows up in its robot list by itself, with presence and last known state.

```text
                                MQTT broker
 AmphiX Forge   ◄──────────►  (on the robot, a server  ◄──────────►  amphix_forge_bridge ◄── /control/joint_states
 (desktop / web)  subscribe     or the cloud)            publish        (rclcpp node)       ◄── /robot/robot_description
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
| `model/manifest` | retained, QoS 1 | The robot's 3D model: `{"v", "rev", "frame", "urdf": <sha256>, "files": [{"uri", "sha256"}], "blobs": [{"sha256", "size", "gzip", "parts"}], "missing": [uri]}`, published after its blobs |
| `model/blob/<sha256>/<part>` | retained, QoS 1 | The URDF, meshes, materials and textures: gzip, in parts of at most 100 KB, named by the SHA-256 of the uncompressed content |
| `image/<ROS topic>` | QoS 1 | Frames of an image topic, e.g. `image/camera/color/image_raw`: `AXIM` header + JPEG or PNG file, at most `image_rate`, **only while an app shows that topic** |
| `watch` | QoS 0 | App heartbeat (every 2 s) that keeps telemetry flowing for 6 s; `images` names the image topics that app shows |
| `command` | QoS 1 | `{"id", "reply_to", "command": {"type"}}` from the app. Retained commands are ignored. `list_images` asks for the image topics and is not passed on to ROS |
| `result/<client>` | QoS 1 | `{"id", "ok", "message"?}` reply to that app; to `list_images` with `"topics": [{"topic", "type": "raw" \| "compressed"}]` |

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

`planning_simulator.launch.py` starts the bridge too, with the same launch arguments
(`forge_bridge:=disable` leaves it out).

Then in AmphiX Forge: **Robots → Add broker**. The scan lists robots on the LAN with the broker
they use; pick one (or type the broker address), enter the `forge` credentials, and the
broker's robots appear in the list. **Connect** starts a robot's telemetry stream.

## What the app sees

| App field | Source |
| --- | --- |
| Joints | `joint_state_topic` (`sensor_msgs/JointState`), all joints in message order, or `joint_names` |
| Joint limits / units | `robot_description_topic` (URDF): revolute in degrees, continuous wrapped to ±180°, prismatic in mm; unknown joints ±180 |
| 3D model | `robot_description_topic` (URDF) and the files its visuals use, see below |
| Battery | `battery_topic` (`sensor_msgs/BatteryState.percentage`) |
| Temperature | `temperature_topic` (`sensor_msgs/Temperature`), else the hottest `/sys/class/thermal` zone ("CPU temp") |
| Mode | `mode_topic` (`std_msgs/String`: `idle` / `running` / `homing` / `estop`) while it publishes at least every 3 s; otherwise tracked by the bridge from the commands it forwarded |
| 3D point cloud | `cloud_topic` (`sensor_msgs/PointCloud2`, default the RealSense `/camera/camera/depth/color/points`), transformed to `base_frame` via tf |
| Recognised objects | `objects_topic` (`autoware_perception_msgs/DetectedObjects`) or `tracked_objects_topic` (`TrackedObjects`, adds ids): most likely class and its probability, centre, yaw, size (polygons by their footprint's extent), speed when known |
| Camera images | Any `sensor_msgs/Image` or `sensor_msgs/CompressedImage` topic, picked in the app, see below |

Values older than 2 s (joints), 6 s (temperature) or 10 s (battery) are sent as "no data".

### Camera images

The app lists every image topic that has a publisher, whatever its name, and shows the one picked
there. Nothing is subscribed to until then, and the subscription ends when the last app looks away.

- Raw images are sent as JPEG: colour, mono, Bayer, YUV 4:2:2 and NV21, 8 or 16 bit. Depth (`16UC1`
  in mm, `32FC1` in m) becomes gray, from the nearest to the farthest point of each image or from 0 to
  `image_depth_max`.
- `CompressedImage` topics with JPEG or 8-bit PNG are passed on unchanged, at their own size;
  `compressedDepth` (PNG) is converted like raw depth. Topics that cannot be shown (e.g. H.264) say so in
  the app.
- The next frame waits until the broker has the last one. On a slow link images come less often, but
  telemetry and commands do not queue up behind them. 1280x720 at 10 Hz takes about 1 MB/s; lower
  `image_max_width`, `image_quality` or `image_rate` for mobile data.
- `publish_images: false` switches all of it off.

### 3D model

The app draws the robot from its own URDF, posed by the joint telemetry. The bridge reads the URDF
from `robot_description_topic`, so `robot_state_publisher` has to run (e.g.
`ros2 launch asr_sdm asr_sdm_description.launch.py`), and collects the visuals' meshes through
`package://` (the package must be installed on the robot) and `file://`:

- OBJ with its MTL and textures (PNG, JPEG), and STL. Other formats, files that are missing or over
  64 MB, and references that leave their package are skipped, logged and listed under `missing`.
- Collision meshes are not sent.
- Everything is uploaded once, in the background, and stays on the broker. After a restart or
  reconnect the bridge compares the manifest there with its own and sends only what changed; files
  of an old model are cleared. For ASR-SDM that is 3.8 MB.

`base_frame` must be a link of the URDF: it becomes the origin of the app's 3D view. Meshes edited
while the bridge runs are picked up at its next start, or when the URDF changes. With
`publish_model: false` nothing is sent; a model already on the broker stays until it is cleared, with
the robot's own credentials (`-u <robot_id> -P ...`):
`mosquitto_sub -t 'amphix/v1/robots/<robot_id>/model/#' --remove-retained -W 5`.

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

C++17. Besides `rclcpp`, `std_msgs`, `sensor_msgs`, `tf2_ros`, `ament_index_cpp` and
`autoware_perception_msgs` it uses libmosquitto (MQTT client, its own network thread with automatic
reconnects), OpenCV (images; not through `cv_bridge`, which may be linked against another OpenCV than
the one in `OpenCV_DIR`), JsonCpp, TinyXML2 (URDF), OpenSSL (SHA-256) and zlib. `rosdep install` gets them all.

| Source | Contents |
| --- | --- |
| `include/amphix_forge_bridge/protocol.hpp` | Topic layout, messages, URDF parsing, unit conversion, mode rules, point cloud filtering / encoding |
| `include/amphix_forge_bridge/mqtt_link.hpp` | libmosquitto wrapper: last will, reconnects, thread-safe publish |
| `include/amphix_forge_bridge/robot_model.hpp` | 3D model: collects, hashes and compresses the URDF's files |
| `include/amphix_forge_bridge/model_publisher.hpp` | Keeps the 3D model on the broker, on its own thread |
| `include/amphix_forge_bridge/image_encoder.hpp` | ROS images to JPEG / PNG |
| `include/amphix_forge_bridge/image_streamer.hpp` | Lists image topics, sends the ones an app shows, on its own thread |
| `include/amphix_forge_bridge/discovery.hpp` | UDP discovery responder |
| `src/bridge_node.cpp` | The ROS 2 node |

```bash
colcon test --packages-select amphix_forge_bridge && colcon test-result --verbose
```

`test_protocol`, `test_robot_model`, `test_image_encoder` and `test_discovery` need nothing else; `test_mqtt_link` and
`test_model_publisher` start a private mosquitto on a free port (skipped when mosquitto is not
installed).
