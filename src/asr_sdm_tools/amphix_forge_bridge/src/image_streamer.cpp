#include "amphix_forge_bridge/image_streamer.hpp"

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace amphix::forge_bridge
{

namespace
{

using namespace std::chrono_literals;

/// How soon a viewer's new choice is noticed.
constexpr auto kTick = 50ms;
/// How often wanted topics without a publisher are looked for.
constexpr auto kSearchPeriod = 500ms;
/// A new subscription has found its publishers by then, if there are any it can hear.
constexpr auto kMatchTimeout = 2s;
/// A frame the broker has not confirmed by then is given up.
constexpr auto kSendTimeout = 3s;
/// More viewers at a time are ignored; each needs a client id of its own.
constexpr std::size_t kMaxViewers = 32;

constexpr const char * kRawType = "sensor_msgs/msg/Image";
constexpr const char * kCompressedType = "sensor_msgs/msg/CompressedImage";

std::int64_t nowMs()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::system_clock::now().time_since_epoch())
    .count();
}

}  // namespace

ImageStreamer::ImageStreamer(
  rclcpp::Node & node, MqttLink & link, const Topics & topics, SteadyClock::duration period,
  const ImageOptions & options)
: node_(node),
  link_(link),
  prefix_(topics.image_prefix),
  period_(period),
  options_(options),
  // Not with the node's own executor: this group runs on our thread.
  group_(node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false))
{
  executor_.add_callback_group(group_, node.get_node_base_interface());
}

ImageStreamer::~ImageStreamer()
{
  stop();
}

void ImageStreamer::start()
{
  stopping_ = false;
  thread_ = std::thread([this] { run(); });
}

void ImageStreamer::stop()
{
  stopping_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
}

std::vector<ImageTopic> ImageStreamer::list() const
{
  std::vector<ImageTopic> topics;
  for (const auto & [name, types] : node_.get_topic_names_and_types()) {
    const auto has = [&types = types](const char * type) {
      return std::find(types.begin(), types.end(), type) != types.end();
    };
    const bool raw = has(kRawType);
    // Topics with subscribers only, e.g. our own after a camera went away, are of no use.
    if ((raw || has(kCompressedType)) && node_.count_publishers(name) > 0) {
      topics.push_back({name, !raw});
    }
  }
  return topics;
}

void ImageStreamer::onWatch(const WatchRequest & request)
{
  const auto now = SteadyClock::now();
  std::lock_guard lock(mutex_);
  if (request.images.empty()) {
    viewers_.erase(request.client);
  } else if (viewers_.count(request.client) > 0 || viewers_.size() < kMaxViewers) {
    viewers_[request.client] = {request.images, now + kWatchTimeout};
  }
}

void ImageStreamer::run()
{
  while (!stopping_ && rclcpp::ok()) {
    update();
    executor_.spin_once(kTick);
  }
  streams_.clear();
}

std::set<std::string> ImageStreamer::wanted()
{
  std::set<std::string> topics;
  if (!link_.connected()) {
    return topics;
  }
  const auto now = SteadyClock::now();
  std::lock_guard lock(mutex_);
  for (auto it = viewers_.begin(); it != viewers_.end();) {
    if (now >= it->second.until) {
      it = viewers_.erase(it);
      continue;
    }
    topics.insert(it->second.images.begin(), it->second.images.end());
    ++it;
  }
  return topics;
}

void ImageStreamer::update()
{
  const auto topics = wanted();
  bool added = false;
  for (auto it = streams_.begin(); it != streams_.end();) {
    if (topics.count(it->first) > 0) {
      ++it;
      continue;
    }
    if (it->second.subscription) {
      RCLCPP_INFO(node_.get_logger(), "images from %s: stopped", it->first.c_str());
    }
    it = streams_.erase(it);
  }
  for (const auto & topic : topics) {
    added = streams_.try_emplace(topic).second || added;
  }
  const auto now = SteadyClock::now();
  for (auto & [topic, stream] : streams_) {
    // The camera went away. It may come back with another QoS: subscribe anew then.
    if (
      stream.subscription && now - stream.subscribed_at > kMatchTimeout &&
      stream.subscription->get_publisher_count() == 0) {
      RCLCPP_INFO(node_.get_logger(), "images from %s: no publisher any more", topic.c_str());
      stream.subscription.reset();
    }
  }

  const bool missing = std::any_of(streams_.begin(), streams_.end(), [](const auto & stream) {
    return !stream.second.subscription;
  });
  if (!missing || (!added && now - searched_at_ < kSearchPeriod)) {
    return;
  }
  searched_at_ = now;
  for (const auto & [topic, compressed] : list()) {
    const auto it = streams_.find(topic);
    if (it != streams_.end() && !it->second.subscription) {
      it->second.subscription = subscribe(topic, compressed);
      it->second.subscribed_at = now;
      RCLCPP_INFO(node_.get_logger(), "images from %s: sending to the app", topic.c_str());
    }
  }
}

rclcpp::SubscriptionBase::SharedPtr ImageStreamer::subscribe(
  const std::string & topic, bool compressed)
{
  // Only the newest image counts. Best effort hears every publisher, but loses many of the large
  // images it gets in fragments: be reliable where all publishers are.
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  const auto publishers = node_.get_publishers_info_by_topic(topic);
  if (std::all_of(publishers.begin(), publishers.end(), [](const auto & publisher) {
        return publisher.qos_profile().reliability() == rclcpp::ReliabilityPolicy::Reliable;
      })) {
    qos.reliable();
  }
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  if (compressed) {
    return node_.create_subscription<sensor_msgs::msg::CompressedImage>(
      topic, qos,
      [this, topic](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        if (due(topic)) {
          send(
            topic,
            encodeCompressedImage(msg->format, msg->data.data(), msg->data.size(), options_));
        }
      },
      options);
  }
  return node_.create_subscription<sensor_msgs::msg::Image>(
    topic, qos,
    [this, topic](sensor_msgs::msg::Image::ConstSharedPtr msg) {
      if (due(topic)) {
        RawImage image;
        image.width = msg->width;
        image.height = msg->height;
        image.step = msg->step;
        image.encoding = msg->encoding;
        image.big_endian = msg->is_bigendian != 0;
        image.data = msg->data.data();
        image.size = msg->data.size();
        send(topic, encodeRawImage(image, options_));
      }
    },
    options);
}

bool ImageStreamer::due(const std::string & topic)
{
  const auto it = streams_.find(topic);
  const auto now = SteadyClock::now();
  if (it == streams_.end() || now < it->second.next_at) {
    return false;
  }
  // Counted from when this frame was due, not from now: a camera whose rate is no multiple of ours
  // would otherwise lose part of a period every time. After a pause it starts over.
  it->second.next_at = std::max(it->second.next_at + period_, now);
  return true;
}

void ImageStreamer::send(const std::string & topic, const ImagePayload & image)
{
  link_.publishAcked(prefix_ + topic, encodeImage(nowMs(), image), false, kSendTimeout, [this] {
    return stopping_.load();
  });
}

}  // namespace amphix::forge_bridge
