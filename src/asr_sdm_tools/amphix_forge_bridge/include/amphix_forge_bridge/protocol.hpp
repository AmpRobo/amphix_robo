#pragma once

/// MQTT layout and pure helpers of the AmphiX Forge bridge (no ROS / MQTT dependency, unit tested).
///
/// Every robot owns `<topic_prefix>/robots/<robot_id>/` on the broker:
///
///   info        retained, QoS 1   descriptor: {"v", "id", "name", "model", "joint_names",
///                                 "joint_limits", "rate_hz", "temperature_label", "host",
///                                 "ros_distro", "domain_id"}; republished when it changes
///   status      retained, QoS 1   {"online": true, "t"}; the last will sets {"online": false}
///   state       retained, QoS 1   {"mode", "battery", "temperature", "t"}: last known, on change
///                                 and at least every kStatePeriod
///   telemetry   QoS 0             {"t", "joints": [deg|null], "battery", "temperature", "mode"}
///                                 at telemetry_rate, only while a `watch` arrived within
///                                 kWatchTimeout (unless telemetry_on_demand is false)
///   cloud       QoS 0             binary point cloud around the robot (see encodeCloud), in
///                                 base_frame, cropped to cloud_range and voxel-filtered; at most
///                                 cloud_rate, only while watched like telemetry
///   objects     QoS 0             recognised objects (see objectsMessage), in base_frame; at most
///                                 objects_rate, only while watched
///   image/<ROS topic>
///               QoS 1             frames of a sensor_msgs/Image or CompressedImage topic (see
///                                 encodeImage), e.g. image/camera/color/image_raw; at most
///                                 image_rate, only while the `watch` of some viewer names it
///   model/manifest
///               retained, QoS 1   the robot's 3D model: {"v", "rev", "frame", "urdf": <sha256>,
///                                 "files": [{"uri", "sha256"}], "blobs": [{"sha256", "size",
///                                 "gzip", "parts"}], "missing": [uri]}; published after its blobs
///   model/blob/<sha256>/<part>
///               retained, QoS 1   the URDF and the files its visuals use (meshes, materials,
///                                 textures): gzip, cut into `parts` messages of at most
///                                 kModelChunkBytes, named by the SHA-256 of the uncompressed bytes
///   watch       QoS 0             {"client", "images"?: [ROS topic]}: viewer heartbeat (app side,
///                                 every 2 s, and at once when `images` changes)
///   command     QoS 1             {"id", "reply_to", "command": {"type":
///                                 "home|run|stop|estop|list_images"}}; retained commands are
///                                 ignored. list_images only asks, the robot is not told.
///   result/<c>  QoS 1             {"id", "ok", "message"?} published to the command's reply_to;
///                                 for list_images also "topics": [{"topic", "type": "raw" |
///                                 "compressed"}], the image topics someone publishes now
///
/// LAN discovery (UDP, port kDiscoveryPort) tells the app which broker the bridge uses:
///   app -> broadcast   {"amphix": "discover", "v": 2}
///   bridge -> app      {"amphix": "announce", "v": 2, "id", "name", "model", "host",
///                       "ros_distro", "domain_id", "broker_url", "broker_port", "topic_prefix"}
///   An empty broker_url means "the broker runs on this robot": the app uses the reply's
///   source address with broker_port.
///
/// Joint positions are sent in degrees for revolute / continuous joints (continuous ones
/// wrapped to [-180, 180)), in millimetres for prismatic joints.
///
/// The app side lives in amphix_forge/backend/robots/bridgeProtocol.ts; keep both in sync.

#include <json/value.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace amphix::forge_bridge
{

constexpr int kProtocolVersion = 2;
constexpr int kDiscoveryPort = 47800;
constexpr int kDefaultMqttPort = 1883;
constexpr int kDefaultMqttsPort = 8883;
constexpr const char * kDefaultTopicPrefix = "amphix/v1";
/// Telemetry keeps flowing this long after the last `watch` heartbeat.
constexpr auto kWatchTimeout = std::chrono::seconds(6);
/// `state` is republished at least this often, even without changes.
constexpr auto kStatePeriod = std::chrono::seconds(30);

constexpr double kDefaultLimitMin = -180.0;
constexpr double kDefaultLimitMax = 180.0;

/// True for "idle", "running", "homing", "estop".
bool isMode(std::string_view mode);

/// Compact single-line JSON (no trailing newline); NaN / inf become null.
std::string encode(const Json::Value & message);

/// Parse a payload; nullopt unless it is a JSON object.
std::optional<Json::Value> decode(std::string_view text);

// ------------------------------------------------------------------ topics

/// One topic level as used for robot / client ids: [A-Za-z0-9._-], 1..64 characters.
bool isTopicLevel(std::string_view level);

/// `a/b/c` made of valid topic levels.
bool isValidPrefix(std::string_view prefix);

/// `value` turned into a valid topic level (invalid characters become '-'); "robot" if empty.
std::string sanitizeTopicLevel(std::string_view value);

struct Topics
{
  std::string info;
  std::string status;
  std::string state;
  std::string telemetry;
  std::string cloud;
  std::string objects;
  std::string watch;
  std::string command;
  /// `.../result/`; a reply topic is this plus one client id level.
  std::string result_prefix;
  std::string model_manifest;
  /// `.../model/blob/`; a part's topic is this plus `<sha256>/<part>`.
  std::string model_blob_prefix;
  /// `.../image`; an image topic's frames go to this plus the ROS topic name (`/camera/...`).
  std::string image_prefix;
};

Topics robotTopics(const std::string & prefix, const std::string & robot_id);

// ------------------------------------------------------------------ broker

struct BrokerAddress
{
  bool tls = false;
  std::string host;
  int port = kDefaultMqttPort;
};

/// `mqtt://` / `tcp://` (plain) or `mqtts://` / `ssl://` / `tls://` URL, or bare `host[:port]`.
/// WebSocket URLs are not supported by the bridge (libmosquitto speaks plain MQTT).
std::optional<BrokerAddress> parseBrokerUrl(std::string_view url);

std::string formatBrokerUrl(const BrokerAddress & address);

bool isLocalHost(std::string_view host);

// ------------------------------------------------------------------ messages

struct AnnounceInfo
{
  std::string robot_id;
  std::string name;
  std::string model;
  std::string host;
  std::string ros_distro;
  int domain_id = 0;
  /// Empty = the broker runs on this robot (see the header comment).
  std::string broker_url;
  int broker_port = kDefaultMqttPort;
  std::string topic_prefix = kDefaultTopicPrefix;
};

bool isDiscover(std::string_view datagram);
Json::Value announce(const AnnounceInfo & info);

Json::Value statusMessage(bool online, std::int64_t t_ms);

struct StateSnapshot
{
  std::string mode = "idle";
  std::optional<double> battery;
  std::optional<double> temperature;
};

Json::Value stateMessage(const StateSnapshot & state, std::int64_t t_ms);

/// Worth republishing: mode changed, or battery / temperature moved by at least 1 (or appeared /
/// disappeared).
bool stateChanged(const StateSnapshot & before, const StateSnapshot & after);

struct CommandRequest
{
  Json::Value id;
  std::string reply_to;
  std::string type;
};

/// A `command` payload; nullopt when malformed or when reply_to is not one of this robot's
/// result topics (the bridge must not be made to publish elsewhere).
std::optional<CommandRequest> parseCommand(std::string_view payload, const Topics & topics);

/// More image topics than this in one `watch` are ignored.
constexpr std::size_t kMaxWatchedImages = 4;

struct WatchRequest
{
  /// The viewer's client id; may be empty.
  std::string client;
  /// ROS image topics it wants to see.
  std::vector<std::string> images;
};

/// A `watch` payload. Anything in it that is malformed is left out: the heartbeat itself counts.
WatchRequest parseWatch(std::string_view payload);

// ------------------------------------------------------------------ joints

enum class JointType { Revolute, Continuous, Prismatic, Other };

struct JointInfo
{
  JointType type = JointType::Revolute;
  /// In display units (deg or mm).
  std::pair<double, double> limits{kDefaultLimitMin, kDefaultLimitMax};
};

/// Movable joints of a URDF, in document order.
struct UrdfJoints
{
  std::vector<std::string> order;
  std::unordered_map<std::string, JointInfo> info;

  const JointInfo * find(const std::string & name) const;
  bool empty() const { return order.empty(); }
};

/// Movable joints of a URDF string, with limits converted to display units.
/// Returns an empty set when the string is not valid XML.
UrdfJoints parseUrdfJoints(const std::string & urdf);

/// A JointState position (rad or m) in display units; `info` may be null (treated as revolute).
double toDisplay(double value, const JointInfo * info);

/// Joint order shown in the app: the whitelist, else the JointState order, else the URDF's.
std::vector<std::string> selectJoints(
  const std::vector<std::string> & whitelist, const std::vector<std::string> & state_names,
  const UrdfJoints & urdf);

struct DescriptorInfo
{
  std::string robot_id;
  std::string name;
  std::string model;
  double rate_hz = 20.0;
  std::string temperature_label;
  std::string host;
  std::string ros_distro;
  int domain_id = 0;
};

/// The `info` payload.
Json::Value descriptor(
  const DescriptorInfo & info, const std::vector<std::string> & joint_names,
  const UrdfJoints & urdf);

// ------------------------------------------------------------------ mode

struct CommandOutcome
{
  std::string mode;
  /// Set when the command must not be forwarded.
  std::optional<std::string> error;
};

/// Bridge-side mode tracking, same rules as the app's simulator.
CommandOutcome applyCommand(const std::string & mode, const std::string & command);

// ------------------------------------------------------------------ host

/// Hottest thermal zone in degrees Celsius, or nullopt when unavailable.
std::optional<double> readCpuTemperature(
  const std::string & pattern = "/sys/class/thermal/thermal_zone*/temp");

// ------------------------------------------------------------------ point cloud

/// `cloud` payload, all little-endian:
///
///   offset  size       field
///        0  4          magic "AXPC"
///        4  1          version (kCloudVersion)
///        5  3          reserved, 0
///        8  8          float64  t: capture time, ms since epoch
///       16  4          float32  scale: metres per coordinate unit (kCloudScale)
///       20  4          float32  range: points are within this many metres of the robot
///       24  4          uint32   count: number of points
///       28  6 * count  int16 x, y, z per point, in base_frame (REP 103: x forward, y left, z up)
constexpr int kCloudVersion = 1;
constexpr std::size_t kCloudHeaderBytes = 28;
/// Millimetres: int16 then reaches +-32.7 m, hence kMaxCloudRange.
constexpr double kCloudScale = 0.001;
constexpr double kMaxCloudRange = 30.0;

struct Point3
{
  float x = 0;
  float y = 0;
  float z = 0;
};

struct CloudFilter
{
  /// m: points farther from the origin (the robot) are dropped. At most kMaxCloudRange.
  double range = 5.0;
  /// m: one point per voxel cube (the first one seen); <= 0 keeps every point.
  double voxel = 0.05;
  /// Thinned evenly to at most this many points.
  std::size_t max_points = 60000;
};

/// `points` (already in the robot's base frame) cropped, voxel-filtered and thinned, as
/// x, y, z triples in kCloudScale units. Non-finite points are skipped.
std::vector<std::int16_t> filterCloud(const std::vector<Point3> & points, const CloudFilter & filter);

/// The binary `cloud` payload for `xyz` (x, y, z triples in `scale` metres).
std::string encodeCloud(
  std::int64_t t_ms, double scale, double range, const std::vector<std::int16_t> & xyz);

// ------------------------------------------------------------------ objects

/// One recognised object, in the robot's base frame.
struct ObjectInfo
{
  /// Tracker id (hex), empty for untracked detections.
  std::string id;
  /// e.g. "pedestrian", "car", "unknown" (see objectLabel).
  std::string label;
  /// 0..1, the probability of `label`.
  double confidence = 0;
  /// m: centre of the object.
  double x = 0;
  double y = 0;
  double z = 0;
  /// rad about z.
  double yaw = 0;
  /// m: extent along the object's own x, y, z.
  double length = 0;
  double width = 0;
  double height = 0;
  /// "box", "cylinder" or "polygon" (drawn by its bounding box).
  std::string shape = "box";
  /// m/s, when the source reports a velocity.
  std::optional<double> speed;
};

/// autoware_perception_msgs/ObjectClassification label as a name; "unknown" when out of range.
std::string objectLabel(int label);

/// Shape type (autoware_perception_msgs/Shape.type) as "box" / "cylinder" / "polygon".
std::string shapeName(int type);

/// Yaw (rad, about z) of a unit quaternion.
double yawOf(double qx, double qy, double qz, double qw);

/// 16-byte UUID as 32 lowercase hex digits.
std::string uuidHex(const std::uint8_t * uuid);

/// Extent (dx, dy) of a footprint polygon; (0, 0) when empty.
std::pair<double, double> footprintSize(const std::vector<std::pair<double, double>> & points);

/// The `objects` payload: {"t", "frame", "objects": [{"id"?, "label", "confidence", "x", "y",
/// "z", "yaw", "size": [length, width, height], "shape", "speed"?}]}, sorted by distance.
Json::Value objectsMessage(
  std::int64_t t_ms, const std::string & frame, std::vector<ObjectInfo> objects);

// ------------------------------------------------------------------ images

/// `image/<ROS topic>` payload, all little-endian:
///
///   offset  size  field
///        0  4     magic "AXIM"
///        4  1     version (kImageVersion)
///        5  1     format (ImageFormat)
///        6  2     uint16   n: length of the encoding name
///        8  8     float64  t: when the bridge received the image, ms since epoch
///       16  4     uint32   width of the ROS image, 0 = see the picture
///       20  4     uint32   height, likewise
///       24  n     encoding of the ROS image, e.g. "rgb8", "16UC1"
///   24 + n  ...   the picture as a JPEG or PNG file; for ImageFormat::Error a text (UTF-8)
constexpr int kImageVersion = 1;
constexpr std::size_t kImageHeaderBytes = 24;

enum class ImageFormat : std::uint8_t {
  /// The topic cannot be shown; the data says why.
  Error = 0,
  Jpeg = 1,
  Png = 2,
};

struct ImagePayload
{
  ImageFormat format = ImageFormat::Error;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::string encoding;
  std::string data;
};

/// The binary payload for `image`.
std::string encodeImage(std::int64_t t_ms, const ImagePayload & image);

struct ImageTopic
{
  std::string topic;
  /// sensor_msgs/CompressedImage rather than sensor_msgs/Image.
  bool compressed = false;
};

/// The `topics` of a list_images result.
Json::Value imageTopicsMessage(const std::vector<ImageTopic> & topics);

/// A fully qualified ROS topic name: `/a/b_c`, made of [A-Za-z0-9_] and at most 256 characters.
bool isRosTopic(std::string_view name);

/// sensor_msgs/BatteryState.percentage (0..1, NaN = unknown) as 0..100.
std::optional<double> batteryPercent(double percentage);

/// `value` as a JSON number, or null.
Json::Value nullable(std::optional<double> value);

}  // namespace amphix::forge_bridge
