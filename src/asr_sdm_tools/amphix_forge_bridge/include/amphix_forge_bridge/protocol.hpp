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
///   watch       QoS 0             {"client"}: viewer heartbeat (app side, every 2 s)
///   command     QoS 1             {"id", "reply_to", "command": {"type": "home|run|stop|estop"}};
///                                 retained commands are ignored
///   result/<c>  QoS 1             {"id", "ok", "message"?} published to the command's reply_to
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
  std::string watch;
  std::string command;
  /// `.../result/`; a reply topic is this plus one client id level.
  std::string result_prefix;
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

/// sensor_msgs/BatteryState.percentage (0..1, NaN = unknown) as 0..100.
std::optional<double> batteryPercent(double percentage);

/// `value` as a JSON number, or null.
Json::Value nullable(std::optional<double> value);

}  // namespace amphix::forge_bridge
