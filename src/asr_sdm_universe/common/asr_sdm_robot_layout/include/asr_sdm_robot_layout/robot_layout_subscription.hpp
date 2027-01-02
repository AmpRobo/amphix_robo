#pragma once

#include "asr_sdm_robot_layout/robot_layout.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>

#include <functional>
#include <optional>
#include <string>

namespace amphix
{

/// Gets the RobotLayout from the topic robot_state_publisher publishes the URDF on.
///
/// The callback is called once, with the first description that is valid. Nodes size their state by
/// it, so a later one with other joints is only reported: the node has to be restarted for it. As
/// long as there is none, a warning is repeated.
class RobotLayoutSubscription
{
public:
  using Callback = std::function<void(const RobotLayout &)>;

  /// `group` is for the callback, by default that of the node.
  RobotLayoutSubscription(
    rclcpp::Node & node, const std::string & topic, Callback on_layout,
    rclcpp::CallbackGroup::SharedPtr group = nullptr);

  RobotLayoutSubscription(const RobotLayoutSubscription &) = delete;
  RobotLayoutSubscription & operator=(const RobotLayoutSubscription &) = delete;

private:
  void onDescription(const std::string & urdf);

  rclcpp::Logger logger_;
  Callback on_layout_;
  std::optional<RobotLayout> layout_;
  rclcpp::TimerBase::SharedPtr reminder_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

}  // namespace amphix
