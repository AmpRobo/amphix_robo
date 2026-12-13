/// ROS 2 node: publishes robot state for AmphiX Forge to an MQTT broker and forwards its commands.
///
/// Subscribes (ROS)
///   joint_state_topic        sensor_msgs/JointState      joint positions
///   robot_description_topic  std_msgs/String (latched)   joint types and limits
///   battery_topic            sensor_msgs/BatteryState    battery percentage
///   temperature_topic        sensor_msgs/Temperature     temperature (else CPU thermal zones)
///   mode_topic               std_msgs/String             robot-reported mode, overrides tracking
/// Publishes (ROS)
///   command_topic            std_msgs/String             "home" | "run" | "stop" | "estop"
///   estop_topic              std_msgs/Bool (latched)     true while the e-stop is latched
///
/// MQTT layout: see include/amphix_forge_bridge/protocol.hpp.

#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "amphix_forge_bridge/discovery.hpp"
#include "amphix_forge_bridge/mqtt_link.hpp"
#include "amphix_forge_bridge/protocol.hpp"

namespace amphix::forge_bridge
{

namespace
{

using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

/// Robot-reported mode older than this is ignored and the bridge's own tracking is used.
constexpr auto kModeStale = 3s;
/// Joint values older than this are sent as null.
constexpr auto kJointsStale = 2s;
constexpr auto kBatteryStale = 10s;
constexpr auto kCpuTemperaturePeriod = 2s;
constexpr auto kTemperatureStale = 6s;
constexpr auto kHousekeepingPeriod = 1s;

std::string hostName()
{
  char buf[256] = {};
  return gethostname(buf, sizeof(buf) - 1) == 0 ? std::string(buf) : std::string("robot");
}

std::string envOr(const char * name, const std::string & fallback)
{
  const char * value = std::getenv(name);
  return value && *value ? std::string(value) : fallback;
}

bool fresh(SteadyClock::time_point at, SteadyClock::duration max_age)
{
  return at != SteadyClock::time_point{} && SteadyClock::now() - at < max_age;
}

std::int64_t nowMs()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::system_clock::now().time_since_epoch())
    .count();
}

}  // namespace

class AmphixForgeBridge : public rclcpp::Node
{
public:
  AmphixForgeBridge() : rclcpp::Node("amphix_forge_bridge")
  {
    const std::string host = hostName();
    std::string robot_id = declare_parameter<std::string>("robot_id", "");
    info_.robot_id = sanitizeTopicLevel(robot_id.empty() ? host : robot_id);
    if (!robot_id.empty() && info_.robot_id != robot_id) {
      RCLCPP_WARN(get_logger(), "robot_id \"%s\" used as \"%s\" (allowed: A-Z a-z 0-9 . _ -)",
                  robot_id.c_str(), info_.robot_id.c_str());
    }
    info_.name = declare_parameter<std::string>("robot_name", "");
    if (info_.name.empty()) {
      info_.name = "ASR-SDM (" + host + ")";
    }
    info_.model = declare_parameter<std::string>("robot_model", "ASR-SDM");
    info_.host = host;
    info_.ros_distro = envOr("ROS_DISTRO", "");
    try {
      info_.domain_id = std::stoi(envOr("ROS_DOMAIN_ID", "0"));
    } catch (const std::exception &) {
      info_.domain_id = 0;
    }
    for (auto & name : declare_parameter<std::vector<std::string>>(
           "joint_names", std::vector<std::string>{})) {
      if (!name.empty()) {
        whitelist_.push_back(std::move(name));
      }
    }
    const auto joint_state_topic =
      declare_parameter<std::string>("joint_state_topic", "/control/joint_states");
    const auto description_topic =
      declare_parameter<std::string>("robot_description_topic", "/robot_description");
    const auto battery_topic = declare_parameter<std::string>("battery_topic", "/battery_state");
    const auto temperature_topic = declare_parameter<std::string>("temperature_topic", "");
    const auto mode_topic = declare_parameter<std::string>("mode_topic", "/amphix_forge/mode");
    const auto command_topic =
      declare_parameter<std::string>("command_topic", "/amphix_forge/command");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/amphix_forge/estop");

    // MQTT
    const auto broker_url = declare_parameter<std::string>("broker_url", "mqtt://localhost:1883");
    const auto broker = parseBrokerUrl(broker_url);
    if (!broker) {
      throw std::invalid_argument(
        "broker_url \"" + broker_url + "\" is not an mqtt:// or mqtts:// address");
    }
    std::string prefix = declare_parameter<std::string>("topic_prefix", kDefaultTopicPrefix);
    if (!isValidPrefix(prefix)) {
      throw std::invalid_argument("topic_prefix \"" + prefix + "\" is not a valid topic prefix");
    }
    topics_ = robotTopics(prefix, info_.robot_id);
    on_demand_ = declare_parameter<bool>("telemetry_on_demand", true);
    const double rate = std::clamp(declare_parameter<double>("telemetry_rate", 20.0), 0.5, 100.0);
    info_.rate_hz = rate;
    info_.temperature_label = temperature_topic.empty() ? "CPU temp" : "Temp";

    MqttConfig mqtt;
    mqtt.host = broker->host;
    mqtt.port = broker->port;
    mqtt.tls = broker->tls;
    mqtt.ca_file = declare_parameter<std::string>("broker_ca_file", "");
    mqtt.username = declare_parameter<std::string>("broker_username", "");
    mqtt.password = declare_parameter<std::string>("broker_password", "");
    if (mqtt.password.empty()) {
      mqtt.password = envOr("AMPHIX_FORGE_MQTT_PASSWORD", "");
    }
    mqtt.client_id = "amphix-bridge-" + info_.robot_id;
    mqtt.will_topic = topics_.status;
    mqtt.will_payload = encode(statusMessage(false, 0));

    // LAN discovery: tell the app which broker to use.
    const bool discovery = declare_parameter<bool>("discovery_enabled", true);
    const int discovery_port =
      static_cast<int>(declare_parameter<int64_t>("discovery_port", kDiscoveryPort));
    announce_.robot_id = info_.robot_id;
    announce_.name = info_.name;
    announce_.model = info_.model;
    announce_.host = host;
    announce_.ros_distro = info_.ros_distro;
    announce_.domain_id = info_.domain_id;
    announce_.topic_prefix = prefix;
    announce_.broker_port = broker->port;
    announce_.broker_url = declare_parameter<std::string>("announce_broker_url", "");
    if (announce_.broker_url.empty() && !isLocalHost(broker->host)) {
      announce_.broker_url = formatBrokerUrl(*broker);
    }
    joint_names_ = whitelist_;

    // ROS interfaces
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    pub_command_ = create_publisher<std_msgs::msg::String>(command_topic, 10);
    pub_estop_ = create_publisher<std_msgs::msg::Bool>(estop_topic, latched);
    pub_estop_->publish(std_msgs::msg::Bool().set__data(false));

    // Best effort receives from both reliable and best-effort publishers.
    sub_joints_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointState(*msg); });
    if (!description_topic.empty()) {
      sub_description_ = create_subscription<std_msgs::msg::String>(
        description_topic, latched,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { onDescription(msg->data); });
    }
    if (!battery_topic.empty()) {
      sub_battery_ = create_subscription<sensor_msgs::msg::BatteryState>(
        battery_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {
          std::lock_guard lock(mutex_);
          battery_ = batteryPercent(msg->percentage);
          battery_at_ = SteadyClock::now();
        });
    }
    if (!temperature_topic.empty()) {
      sub_temperature_ = create_subscription<sensor_msgs::msg::Temperature>(
        temperature_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Temperature::ConstSharedPtr msg) {
          std::lock_guard lock(mutex_);
          temperature_ = std::isfinite(msg->temperature)
                           ? std::optional<double>(msg->temperature)
                           : std::nullopt;
          temperature_at_ = SteadyClock::now();
        });
    } else {
      timer_cpu_ = create_wall_timer(kCpuTemperaturePeriod, [this] { readCpu(); });
      readCpu();
    }
    if (!mode_topic.empty()) {
      sub_mode_ = create_subscription<std_msgs::msg::String>(
        mode_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr msg) { onMode(msg->data); });
    }

    auto log = [logger = get_logger()](LogLevel level, const std::string & text) {
      switch (level) {
        case LogLevel::Debug:
          RCLCPP_DEBUG(logger, "%s", text.c_str());
          break;
        case LogLevel::Info:
          RCLCPP_INFO(logger, "%s", text.c_str());
          break;
        case LogLevel::Warn:
          RCLCPP_WARN(logger, "%s", text.c_str());
          break;
      }
    };

    link_ = std::make_unique<MqttLink>(
      mqtt, [this](bool connected, const std::string &) { onBroker(connected); },
      [this](const std::string & topic, const std::string & payload, bool retained) {
        onMqttMessage(topic, payload, retained);
      },
      log);
    link_->start();

    if (discovery) {
      discovery_ = std::make_unique<DiscoveryResponder>(
        discovery_port, [this] { return announce(announce_); }, log);
      try {
        discovery_->start();
      } catch (const std::exception & err) {
        // Not fatal: the robot is still reachable through its broker.
        RCLCPP_WARN(get_logger(), "LAN discovery disabled: %s", err.what());
        discovery_.reset();
      }
    }

    timer_telemetry_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
      [this] { publishTelemetry(); });
    timer_housekeeping_ = create_wall_timer(kHousekeepingPeriod, [this] { housekeeping(); });

    RCLCPP_INFO(
      get_logger(),
      "\"%s\": broker %s, topics %s/robots/%s/..., joints from %s, commands on %s%s",
      info_.name.c_str(), formatBrokerUrl(*broker).c_str(), prefix.c_str(),
      info_.robot_id.c_str(), joint_state_topic.c_str(), command_topic.c_str(),
      on_demand_ ? ", telemetry on demand" : "");
  }

  ~AmphixForgeBridge() override
  {
    // Network threads call back into this node: stop them before members go away.
    if (discovery_) {
      discovery_->stop();
    }
    if (link_) {
      link_->stop(topics_.status, encode(statusMessage(false, nowMs())));
    }
  }

private:
  // ------------------------------------------------------------ MQTT (network thread)

  void onBroker(bool connected)
  {
    if (!connected) {
      return;
    }
    // Clean session: subscribe and announce again after every (re)connect.
    link_->subscribe(topics_.command, 1);
    link_->subscribe(topics_.watch, 0);
    publishInfo();
    link_->publish(topics_.status, encode(statusMessage(true, nowMs())), 1, true);
    publishState(true);
  }

  void onMqttMessage(const std::string & topic, const std::string & payload, bool retained)
  {
    if (topic == topics_.watch) {
      std::lock_guard lock(mutex_);
      watched_until_ = SteadyClock::now() + kWatchTimeout;
      return;
    }
    if (topic != topics_.command) {
      return;
    }
    if (retained) {
      // A retained command would replay on every reconnect: never act on it.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                           "ignoring a retained message on %s; clear it with an empty retained "
                           "publish",
                           topics_.command.c_str());
      return;
    }
    const auto request = parseCommand(payload, topics_);
    if (!request) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "ignoring malformed command");
      return;
    }
    const auto [ok, message] = runCommand(request->type);
    Json::Value reply(Json::objectValue);
    reply["id"] = request->id;
    reply["ok"] = ok;
    if (!message.empty()) {
      reply["message"] = message;
    }
    link_->publish(request->reply_to, encode(reply), 1, false);
  }

  // ------------------------------------------------------------ timers (executor)

  void publishTelemetry()
  {
    if (!link_->connected()) {
      return;
    }
    Json::Value frame(Json::objectValue);
    frame["t"] = static_cast<Json::Int64>(nowMs());
    {
      std::lock_guard lock(mutex_);
      if (on_demand_ && SteadyClock::now() >= watched_until_) {
        return;
      }
      const bool joints_fresh = fresh(positions_at_, kJointsStale);
      Json::Value joints(Json::arrayValue);
      for (const auto & name : joint_names_) {
        const auto it = positions_.find(name);
        joints.append(
          joints_fresh && it != positions_.end()
            ? nullable(toDisplay(it->second, urdf_.find(name)))
            : Json::Value(Json::nullValue));
      }
      const auto state = snapshot();
      frame["joints"] = joints;
      frame["battery"] = nullable(state.battery);
      frame["temperature"] = nullable(state.temperature);
      frame["mode"] = state.mode;
    }
    link_->publish(topics_.telemetry, encode(frame), 0, false);
  }

  void housekeeping()
  {
    if (!link_->connected()) {
      return;
    }
    bool info_changed = false;
    {
      std::lock_guard lock(mutex_);
      info_changed = version_ != published_version_;
    }
    if (info_changed) {
      publishInfo();
    }
    publishState(false);
  }

  void publishInfo()
  {
    std::string payload;
    {
      std::lock_guard lock(mutex_);
      payload = encode(descriptor(info_, joint_names_, urdf_));
      published_version_ = version_;
    }
    link_->publish(topics_.info, payload, 1, true);
  }

  /// Retained last-known state: on change, and at least every kStatePeriod.
  void publishState(bool force)
  {
    std::string payload;
    {
      std::lock_guard lock(mutex_);
      const auto state = snapshot();
      const auto now = SteadyClock::now();
      if (!force && !stateChanged(published_state_, state) &&
          now - published_state_at_ < kStatePeriod) {
        return;
      }
      published_state_ = state;
      published_state_at_ = now;
      payload = encode(stateMessage(state, nowMs()));
    }
    link_->publish(topics_.state, payload, 1, true);
  }

  // ------------------------------------------------------------ commands

  std::pair<bool, std::string> runCommand(const std::string & command)
  {
    {
      std::lock_guard lock(mutex_);
      const auto outcome = applyCommand(currentMode(), command);
      if (outcome.error) {
        return {false, *outcome.error};
      }
      mode_ = outcome.mode;
    }
    pub_command_->publish(std_msgs::msg::String().set__data(command));
    if (command == "estop") {
      pub_estop_->publish(std_msgs::msg::Bool().set__data(true));
    } else if (command == "home") {
      pub_estop_->publish(std_msgs::msg::Bool().set__data(false));
    }
    RCLCPP_INFO(get_logger(), "command from AmphiX Forge: %s", command.c_str());
    publishState(true);
    return {true, {}};
  }

  // ------------------------------------------------------------ ROS callbacks

  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    std::lock_guard lock(mutex_);
    const std::size_t n = std::min(msg.name.size(), msg.position.size());
    for (std::size_t i = 0; i < n; ++i) {
      positions_[msg.name[i]] = msg.position[i];
    }
    positions_at_ = SteadyClock::now();
    bool added = false;
    for (const auto & name : msg.name) {
      if (std::find(state_names_.begin(), state_names_.end(), name) == state_names_.end()) {
        state_names_.push_back(name);
        added = true;
      }
    }
    if (added) {
      refreshJoints();
    }
  }

  void onDescription(const std::string & urdf)
  {
    auto joints = parseUrdfJoints(urdf);
    if (joints.empty()) {
      RCLCPP_WARN(get_logger(), "robot_description has no movable joints or is not valid URDF");
    }
    std::lock_guard lock(mutex_);
    urdf_ = std::move(joints);
    ++version_;  // limits may have changed
    refreshJoints();
  }

  void onMode(const std::string & text)
  {
    std::string mode = text;
    mode.erase(0, mode.find_first_not_of(" \t\r\n"));
    mode.erase(mode.find_last_not_of(" \t\r\n") + 1);
    std::transform(mode.begin(), mode.end(), mode.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    if (!isMode(mode)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "ignoring unknown mode \"%s\"", text.c_str());
      return;
    }
    std::lock_guard lock(mutex_);
    robot_mode_ = mode;
    robot_mode_at_ = SteadyClock::now();
  }

  void readCpu()
  {
    const auto value = readCpuTemperature();
    std::lock_guard lock(mutex_);
    temperature_ = value;
    temperature_at_ = SteadyClock::now();
  }

  // ------------------------------------------------------------ helpers (caller holds the lock)

  void refreshJoints()
  {
    auto names = selectJoints(whitelist_, state_names_, urdf_);
    if (names != joint_names_) {
      joint_names_ = std::move(names);
      ++version_;
    }
  }

  std::string currentMode() const
  {
    return !robot_mode_.empty() && fresh(robot_mode_at_, kModeStale) ? robot_mode_ : mode_;
  }

  StateSnapshot snapshot() const
  {
    StateSnapshot s;
    s.mode = currentMode();
    s.battery = fresh(battery_at_, kBatteryStale) ? battery_ : std::nullopt;
    s.temperature = fresh(temperature_at_, kTemperatureStale) ? temperature_ : std::nullopt;
    return s;
  }

  DescriptorInfo info_;
  AnnounceInfo announce_;
  Topics topics_;
  bool on_demand_ = true;
  std::vector<std::string> whitelist_;

  std::mutex mutex_;
  UrdfJoints urdf_;
  std::vector<std::string> state_names_;
  std::vector<std::string> joint_names_;
  std::uint64_t version_ = 0;
  std::uint64_t published_version_ = 0;
  std::unordered_map<std::string, double> positions_;
  SteadyClock::time_point positions_at_{};
  std::optional<double> battery_;
  SteadyClock::time_point battery_at_{};
  std::optional<double> temperature_;
  SteadyClock::time_point temperature_at_{};
  std::string robot_mode_;
  SteadyClock::time_point robot_mode_at_{};
  std::string mode_ = "idle";
  SteadyClock::time_point watched_until_{};
  StateSnapshot published_state_;
  SteadyClock::time_point published_state_at_{};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_command_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_estop_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_description_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr sub_battery_;
  rclcpp::Subscription<sensor_msgs::msg::Temperature>::SharedPtr sub_temperature_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::TimerBase::SharedPtr timer_cpu_;
  rclcpp::TimerBase::SharedPtr timer_telemetry_;
  rclcpp::TimerBase::SharedPtr timer_housekeeping_;
  std::unique_ptr<MqttLink> link_;
  std::unique_ptr<DiscoveryResponder> discovery_;
};

}  // namespace amphix::forge_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<amphix::forge_bridge::AmphixForgeBridge>());
  } catch (const std::exception & err) {
    std::cerr << "amphix_forge_bridge: " << err.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
