/// ROS 2 node: publishes robot state for AmphiX Forge to an MQTT broker and forwards its commands.
///
/// Subscribes (ROS)
///   joint_state_topic        sensor_msgs/JointState      joint positions
///   robot_description_topic  std_msgs/String (latched)   joint types and limits, 3D model
///   battery_topic            sensor_msgs/BatteryState    battery percentage
///   temperature_topic        sensor_msgs/Temperature     temperature (else CPU thermal zones)
///   mode_topic               std_msgs/String             robot-reported mode, overrides tracking
///   cloud_topic              sensor_msgs/PointCloud2     3D surroundings (sent in base_frame)
///   objects_topic            autoware_perception_msgs/DetectedObjects   recognised objects
///   tracked_objects_topic    autoware_perception_msgs/TrackedObjects    the same, with ids
///   /tf, /tf_static                                      sensor / object frames -> base_frame
///   any sensor_msgs/Image, CompressedImage topic, while an app shows it (see image_streamer.hpp)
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
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "amphix_forge_bridge/discovery.hpp"
#include "amphix_forge_bridge/image_streamer.hpp"
#include "amphix_forge_bridge/model_publisher.hpp"
#include "amphix_forge_bridge/mqtt_link.hpp"
#include "amphix_forge_bridge/protocol.hpp"
#include "amphix_forge_bridge/robot_model.hpp"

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

/// Period of at most `rate_hz` (clamped to 0.5 .. 30 Hz).
SteadyClock::duration periodOf(double rate_hz)
{
  return std::chrono::duration_cast<SteadyClock::duration>(
    std::chrono::duration<double>(1.0 / std::clamp(rate_hz, 0.5, 30.0)));
}

int intParameter(std::int64_t value, int min, int max)
{
  return static_cast<int>(std::clamp<std::int64_t>(value, min, max));
}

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

std::optional<std::string> packageShare(const std::string & package)
{
  try {
    return ament_index_cpp::get_package_share_directory(package);
  } catch (const std::exception &) {
    return std::nullopt;  // not installed on this robot, or not a package name
  }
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
      declare_parameter<std::string>("robot_description_topic", "/robot/robot_description");
    const auto battery_topic = declare_parameter<std::string>("battery_topic", "/battery_state");
    const auto temperature_topic = declare_parameter<std::string>("temperature_topic", "");
    const auto mode_topic = declare_parameter<std::string>("mode_topic", "/amphix_forge/mode");
    const auto command_topic =
      declare_parameter<std::string>("command_topic", "/amphix_forge/command");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/amphix_forge/estop");

    // 3D view: point cloud and recognised objects, both sent in base_frame.
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    const bool publish_model = declare_parameter<bool>("publish_model", true);
    const auto cloud_topic =
      declare_parameter<std::string>("cloud_topic", "/camera/camera/depth/color/points");
    cloud_filter_.range =
      std::clamp(declare_parameter<double>("cloud_range", 5.0), 0.5, kMaxCloudRange);
    cloud_filter_.voxel = declare_parameter<double>("cloud_voxel", 0.05);
    cloud_filter_.max_points = static_cast<std::size_t>(
      std::max<int64_t>(declare_parameter<int64_t>("cloud_max_points", 60000), 1));
    cloud_period_ = periodOf(declare_parameter<double>("cloud_rate", 10.0));
    const auto objects_topic = declare_parameter<std::string>(
      "objects_topic", "/perception/object_recognition/detection/objects");
    const auto tracked_objects_topic =
      declare_parameter<std::string>("tracked_objects_topic", "");
    objects_range_ = declare_parameter<double>("objects_range", 10.0);
    objects_period_ = periodOf(declare_parameter<double>("objects_rate", 10.0));

    // Camera view: any image topic the app picks.
    const bool publish_images = declare_parameter<bool>("publish_images", true);
    const auto image_period = periodOf(declare_parameter<double>("image_rate", 10.0));
    ImageOptions image_options;
    image_options.max_width =
      intParameter(declare_parameter<int64_t>("image_max_width", 1280), 0, 16384);
    image_options.quality = intParameter(declare_parameter<int64_t>("image_quality", 75), 1, 100);
    image_options.depth_max = std::max(declare_parameter<double>("image_depth_max", 0.0), 0.0);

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
    if (!cloud_topic.empty() || !objects_topic.empty() || !tracked_objects_topic.empty()) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      // On this node, with its own spin thread for /tf.
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this);
    }
    if (!cloud_topic.empty()) {
      sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(*msg); });
    }
    if (!objects_topic.empty()) {
      sub_objects_ = create_subscription<autoware_perception_msgs::msg::DetectedObjects>(
        objects_topic, rclcpp::SensorDataQoS(),
        [this](autoware_perception_msgs::msg::DetectedObjects::ConstSharedPtr msg) {
          onObjects(msg->header, msg->objects);
        });
    }
    if (!tracked_objects_topic.empty()) {
      sub_tracked_ = create_subscription<autoware_perception_msgs::msg::TrackedObjects>(
        tracked_objects_topic, rclcpp::SensorDataQoS(),
        [this](autoware_perception_msgs::msg::TrackedObjects::ConstSharedPtr msg) {
          onObjects(msg->header, msg->objects);
        });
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
    if (publish_model && !description_topic.empty()) {
      model_ = std::make_unique<ModelPublisher>(*link_, topics_, base_frame_, packageShare, log);
      model_->start();
    }
    if (publish_images) {
      images_ = std::make_unique<ImageStreamer>(*this, *link_, topics_, image_period, image_options);
      images_->start();
    }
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
    if (images_) {
      images_->stop();
    }
    if (model_) {
      model_->stop();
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
    if (model_) {
      model_->onConnected();
    }
  }

  void onMqttMessage(const std::string & topic, const std::string & payload, bool retained)
  {
    if (topic == topics_.watch) {
      if (images_) {
        images_->onWatch(parseWatch(payload));
      }
      std::lock_guard lock(mutex_);
      watched_until_ = SteadyClock::now() + kWatchTimeout;
      return;
    }
    if (model_ && topic == topics_.model_manifest) {
      model_->onManifest(payload, retained);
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
    Json::Value reply(Json::objectValue);
    reply["id"] = request->id;
    if (request->type == "list_images") {
      reply["ok"] = images_ != nullptr;
      if (images_) {
        reply["topics"] = imageTopicsMessage(images_->list());
      } else {
        reply["message"] = "Images are switched off on this robot (publish_images).";
      }
      link_->publish(request->reply_to, encode(reply), 1, false);
      return;
    }
    const auto [ok, message] = runCommand(request->type);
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

  // ------------------------------------------------------------ 3D view (executor)

  /// True when the app is watching and `last` is about `period` ago or more (then `last` = now).
  /// 20% slack: a source publishing at exactly the cap rate jitters around `period`, and a strict
  /// check would drop every other message.
  bool streamDue(SteadyClock::time_point & last, SteadyClock::duration period)
  {
    if (!link_->connected()) {
      return false;
    }
    const auto now = SteadyClock::now();
    std::lock_guard lock(mutex_);
    if ((on_demand_ && now >= watched_until_) || now - last < period - period / 5) {
      return false;
    }
    last = now;
    return true;
  }

  /// `frame` -> base_frame at the latest time; nullopt (with a throttled warning) when unknown.
  std::optional<tf2::Transform> toBase(const std::string & frame)
  {
    if (frame.empty() || frame == base_frame_) {
      return tf2::Transform::getIdentity();
    }
    try {
      const auto t =
        tf_buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero).transform;
      return tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    } catch (const tf2::TransformException & err) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "no transform %s -> %s: %s",
                           frame.c_str(), base_frame_.c_str(), err.what());
      return std::nullopt;
    }
  }

  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (!streamDue(cloud_sent_at_, cloud_period_)) {
      return;
    }
    const auto transform = toBase(msg.header.frame_id);
    if (!transform) {
      return;
    }
    std::vector<Point3> points;
    try {
      points.reserve(static_cast<std::size_t>(msg.width) * msg.height);
      sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
          continue;
        }
        const tf2::Vector3 p = *transform * tf2::Vector3(*x, *y, *z);
        points.push_back(
          {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())});
      }
    } catch (const std::exception & err) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "cloud without x/y/z: %s",
                           err.what());
      return;
    }
    const auto xyz = filterCloud(points, cloud_filter_);
    link_->publish(
      topics_.cloud, encodeCloud(nowMs(), kCloudScale, cloud_filter_.range, xyz), 0, false);
  }

  /// DetectedObject / TrackedObject -> ObjectInfo in base_frame.
  template <class Object>
  ObjectInfo toInfo(const Object & object, const tf2::Transform & transform) const
  {
    ObjectInfo info;
    // The most likely class; no classification = unknown with the existence probability.
    info.label = "unknown";
    info.confidence = object.existence_probability;
    float best = -1;
    for (const auto & c : object.classification) {
      if (c.probability > best) {
        best = c.probability;
        info.label = objectLabel(c.label);
        info.confidence = c.probability;
      }
    }
    const auto & pose = object.kinematics.pose_with_covariance.pose;
    const tf2::Vector3 p =
      transform * tf2::Vector3(pose.position.x, pose.position.y, pose.position.z);
    const tf2::Quaternion q =
      transform.getRotation() * tf2::Quaternion(pose.orientation.x, pose.orientation.y,
                                                pose.orientation.z, pose.orientation.w);
    info.x = p.x();
    info.y = p.y();
    info.z = p.z();
    info.yaw = yawOf(q.x(), q.y(), q.z(), q.w());
    info.shape = shapeName(object.shape.type);
    info.length = object.shape.dimensions.x;
    info.width = object.shape.dimensions.y;
    info.height = object.shape.dimensions.z;
    if (object.shape.type == autoware_perception_msgs::msg::Shape::CYLINDER) {
      info.width = info.length;  // dimensions.x is the diameter
    } else if (object.shape.type == autoware_perception_msgs::msg::Shape::POLYGON) {
      std::vector<std::pair<double, double>> footprint;
      for (const auto & point : object.shape.footprint.points) {
        footprint.emplace_back(point.x, point.y);
      }
      std::tie(info.length, info.width) = footprintSize(footprint);
    }
    // Twist is in the object's own frame: its length does not depend on the frame.
    const auto & v = object.kinematics.twist_with_covariance.twist.linear;
    if constexpr (std::is_same_v<Object, autoware_perception_msgs::msg::TrackedObject>) {
      info.id = uuidHex(object.object_id.uuid.data());
      info.speed = std::hypot(v.x, v.y);
    } else if (object.kinematics.has_twist) {
      info.speed = std::hypot(v.x, v.y);
    }
    return info;
  }

  template <class Object>
  void onObjects(const std_msgs::msg::Header & header, const std::vector<Object> & objects)
  {
    if (!streamDue(objects_sent_at_, objects_period_)) {
      return;
    }
    const auto transform = toBase(header.frame_id);
    if (!transform) {
      return;
    }
    std::vector<ObjectInfo> infos;
    for (const auto & object : objects) {
      auto info = toInfo(object, *transform);
      if (objects_range_ <= 0 || std::hypot(info.x, info.y) <= objects_range_) {
        infos.push_back(std::move(info));
      }
    }
    link_->publish(
      topics_.objects, encode(objectsMessage(nowMs(), base_frame_, std::move(infos))), 0, false);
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
    if (model_) {
      model_->setDescription(urdf);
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

  std::string base_frame_ = "base_link";
  CloudFilter cloud_filter_;
  SteadyClock::duration cloud_period_{};
  SteadyClock::time_point cloud_sent_at_{};
  double objects_range_ = 10.0;
  SteadyClock::duration objects_period_{};
  SteadyClock::time_point objects_sent_at_{};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_command_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_estop_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_description_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr sub_battery_;
  rclcpp::Subscription<sensor_msgs::msg::Temperature>::SharedPtr sub_temperature_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<autoware_perception_msgs::msg::DetectedObjects>::SharedPtr sub_objects_;
  rclcpp::Subscription<autoware_perception_msgs::msg::TrackedObjects>::SharedPtr sub_tracked_;
  rclcpp::TimerBase::SharedPtr timer_cpu_;
  rclcpp::TimerBase::SharedPtr timer_telemetry_;
  rclcpp::TimerBase::SharedPtr timer_housekeeping_;
  std::unique_ptr<MqttLink> link_;
  /// Null when publish_model is false. After link_, which it uses.
  std::unique_ptr<ModelPublisher> model_;
  /// Null when publish_images is false. After link_, which it uses.
  std::unique_ptr<ImageStreamer> images_;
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
