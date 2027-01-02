#include "asr_sdm_robot_layout/robot_layout_subscription.hpp"
#include "urdf.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;

class RobotLayoutSubscriptionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void publish(const std::string & urdf)
  {
    std_msgs::msg::String msg;
    msg.data = urdf;
    publisher_->publish(msg);
  }

  void subscribe()
  {
    subscription_ = std::make_unique<amphix::RobotLayoutSubscription>(
      *node_, "test_robot_description",
      [this](const amphix::RobotLayout & layout) { units_.push_back(layout.numUnits()); });
  }

  void spin(std::size_t calls, std::chrono::milliseconds time)
  {
    const auto end = std::chrono::steady_clock::now() + time;
    while (units_.size() < calls && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      rclcpp::sleep_for(5ms);
    }
  }

  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_robot_layout_subscription");
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_ =
    node_->create_publisher<std_msgs::msg::String>(
      "test_robot_description", rclcpp::QoS(1).transient_local());
  std::unique_ptr<amphix::RobotLayoutSubscription> subscription_;
  std::vector<std::size_t> units_;
};

TEST_F(RobotLayoutSubscriptionTest, GetsADescriptionPublishedBefore)
{
  publish(robotUrdf(5));
  subscribe();
  spin(1, 5s);
  EXPECT_EQ(units_, std::vector<std::size_t>{5});
}

TEST_F(RobotLayoutSubscriptionTest, TakesTheFirstValidDescriptionOnly)
{
  subscribe();
  publish("no xml");
  spin(1, 300ms);
  EXPECT_TRUE(units_.empty());
  publish(robotUrdf(4));
  spin(1, 5s);
  publish(robotUrdf(6));
  spin(2, 300ms);
  EXPECT_EQ(units_, std::vector<std::size_t>{4});
}
