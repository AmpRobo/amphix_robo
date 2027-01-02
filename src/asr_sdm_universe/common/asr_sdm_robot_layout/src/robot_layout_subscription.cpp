#include "asr_sdm_robot_layout/robot_layout_subscription.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace amphix
{

RobotLayoutSubscription::RobotLayoutSubscription(
  rclcpp::Node & node, const std::string & topic, Callback on_layout,
  rclcpp::CallbackGroup::SharedPtr group)
: logger_(node.get_logger()), on_layout_(std::move(on_layout))
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  subscription_ = node.create_subscription<std_msgs::msg::String>(
    topic, rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr msg) { onDescription(msg->data); }, options);
  reminder_ = node.create_wall_timer(
    std::chrono::seconds(5),
    [this]() {
      RCLCPP_WARN(
        logger_, "still waiting for a valid robot description on %s, is robot_state_publisher "
        "running?", subscription_->get_topic_name());
    },
    group);
}

void RobotLayoutSubscription::onDescription(const std::string & urdf)
{
  RobotLayout layout;
  try {
    layout = robotLayoutFromUrdf(urdf);
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(logger_, "ignoring %s: %s", subscription_->get_topic_name(), e.what());
    return;
  }
  if (layout_) {
    if (*layout_ != layout) {
      RCLCPP_ERROR(
        logger_, "the joints in %s have changed, restart this node to use them",
        subscription_->get_topic_name());
    }
    return;
  }
  reminder_->cancel();
  layout_ = layout;
  RCLCPP_INFO(
    logger_, "robot description: %zu units, %zu joints", layout.numUnits(), layout.numJoints());
  on_layout_(layout);
}

}  // namespace amphix
