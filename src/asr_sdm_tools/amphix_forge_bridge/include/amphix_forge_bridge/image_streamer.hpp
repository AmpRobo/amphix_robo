#pragma once

/// Sends the ROS image topics that viewers of the app ask for. A topic is subscribed to only while
/// some viewer's `watch` heartbeats name it.
///
/// Works on its own thread with its own executor: compressing images and waiting for the broker
/// must hold up neither the telemetry nor the MQTT network thread. Each frame is sent at QoS 1 and
/// the next one only once the broker has it, so on a slow link the rate drops instead of a backlog
/// building up in front of the telemetry.

#include "amphix_forge_bridge/image_encoder.hpp"
#include "amphix_forge_bridge/mqtt_link.hpp"
#include "amphix_forge_bridge/protocol.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace amphix::forge_bridge
{

class ImageStreamer
{
public:
  using SteadyClock = std::chrono::steady_clock;

  /// `node` and `link` must outlive this object. At most one frame per topic and `period`.
  ImageStreamer(
    rclcpp::Node & node, MqttLink & link, const Topics & topics, SteadyClock::duration period,
    const ImageOptions & options);
  ~ImageStreamer();

  ImageStreamer(const ImageStreamer &) = delete;
  ImageStreamer & operator=(const ImageStreamer &) = delete;

  void start();
  void stop();

  /// The image topics somebody publishes right now, by name. Any thread.
  std::vector<ImageTopic> list() const;

  /// A viewer's heartbeat: it wants exactly these topics for the next kWatchTimeout. Any thread.
  void onWatch(const WatchRequest & request);

private:
  struct Viewer
  {
    std::vector<std::string> images;
    SteadyClock::time_point until;
  };
  struct Stream
  {
    rclcpp::SubscriptionBase::SharedPtr subscription;
    SteadyClock::time_point subscribed_at{};
    /// The next frame is due.
    SteadyClock::time_point next_at{};
  };

  void run();
  std::set<std::string> wanted();
  /// Subscribe to what is wanted and exists, drop the rest.
  void update();
  rclcpp::SubscriptionBase::SharedPtr subscribe(const std::string & topic, bool compressed);
  /// A frame of the topic may go out now, at most one per period on average.
  bool due(const std::string & topic);
  void send(const std::string & topic, const ImagePayload & image);

  rclcpp::Node & node_;
  MqttLink & link_;
  const std::string prefix_;
  const SteadyClock::duration period_;
  const ImageOptions options_;

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  std::atomic<bool> stopping_{false};

  std::mutex mutex_;
  /// By client id.
  std::map<std::string, Viewer> viewers_;

  /// Thread only, by ROS topic. No subscription: nobody publishes the topic yet.
  std::map<std::string, Stream> streams_;
  SteadyClock::time_point searched_at_{};
};

}  // namespace amphix::forge_bridge
