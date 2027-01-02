#include "asr_sdm_control_msgs/msg/actuator_cmd.hpp"
#include "asr_sdm_robot_layout/robot_layout_subscription.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>

namespace
{
using namespace std::chrono_literals;
using ActuatorCmd = asr_sdm_control_msgs::msg::ActuatorCmd;
using Joy = sensor_msgs::msg::Joy;
using Clock = std::chrono::steady_clock;
constexpr auto kInputTimeout = 300ms;
// The gamepad has two sticks and a D-pad, one for each of the first three joints.
constexpr size_t kMaxControlledJoints = 3;

class ActuatorTeleop : public rclcpp::Node
{
public:
  ActuatorTeleop()
  : Node("asr_sdm_actuator_teleop"), deadzone_(declare_parameter("deadzone", 0.08)),
    layout_sub_(
      *this, "/robot/robot_description",
      [this](const amphix::RobotLayout & layout) {onLayout(layout);})
  {
    pub_ = create_publisher<ActuatorCmd>("/robot/asr_sdm/actuator_cmd", 1);
    // Start only after the first valid input. Repeat the stop while input is absent.
    watchdog_ = create_wall_timer(kInputTimeout, [this]() {onTimeout();}, nullptr, false);
    sub_ = create_subscription<Joy>("joy", 1, [this](const Joy & joy) {onJoy(joy);});
  }

  void stopBeforeShutdown()
  {
    // ROS can run this on its signal thread. Never let a later callback resume motion.
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = Mode::ShuttingDown;
    if (!last_input_) {
      return;
    }
    try {
      publish(0);
      if (!pub_->wait_for_all_acked(100ms)) {
        RCLCPP_WARN(get_logger(), "Timed out waiting for the final stop acknowledgement");
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Could not confirm the final stop command: %s", error.what());
    }
  }

private:
  enum class Mode {Active, ScrewsStopped, WaitingForRelease, ShuttingDown};

  void onLayout(const amphix::RobotLayout & layout)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    num_units_ = layout.numUnits();
    if (layout.numJoints() > kMaxControlledJoints) {
      RCLCPP_WARN(
        get_logger(), "The gamepad controls the first %zu of %zu joints, the others get no command",
        kMaxControlledJoints, layout.numJoints());
    }
  }

  void onTimeout()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != Mode::ShuttingDown && last_input_ &&
      Clock::now() - *last_input_ >= kInputTimeout)
    {
      mode_ = Mode::WaitingForRelease;
      publish(0);
    }
  }

  void onJoy(const Joy & joy)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ == Mode::ShuttingDown || num_units_ == 0) {
      return;
    }

    // SDL game_controller_node: LX, LY, RX, RY, L2, R2. Triggers go from 0 to -1.
    const auto & axes = joy.axes;
    const auto & buttons = joy.buttons;
    if (axes.size() < 6 || buttons.size() < 15 || axes[4] > 0 || axes[5] > 0 ||
      !std::all_of(axes.begin(), axes.begin() + 6, [](float x) {return x >= -1.0f && x <= 1.0f;}))
    {
      mode_ = Mode::WaitingForRelease;
      if (last_input_) {
        publish(0);
      }
      return;
    }

    const auto now = Clock::now();
    const auto elapsed = last_input_ ? now - *last_input_ : Clock::duration::zero();
    // A reconnect can be dispatched before an overdue timer callback.
    if (elapsed >= kInputTimeout) {
      mode_ = Mode::WaitingForRelease;
    }
    last_input_ = now;
    watchdog_->reset();

    const bool released = !buttons[0] && axes[4] == 0 && axes[5] == 0;
    if (mode_ == Mode::WaitingForRelease) {
      if (released) {
        mode_ = Mode::Active;
      }
      publish(0);
      return;
    }

    // Cross stops only the screws. Joint controls remain available.
    if (buttons[0]) {
      mode_ = Mode::ScrewsStopped;
    } else if (released) {
      mode_ = Mode::Active;
    }
    const double speed = mode_ == Mode::Active ? 20.0 * (axes[4] - axes[5]) : 0.0;

    if (buttons[3]) {  // Triangle
      angles_.fill(0.0);
    } else {
      // Yaw and pitch for each pair: left stick, D-pad, right stick. Left/up are positive.
      const double input[] = {
        axes[0], axes[1],
        double(buttons[13]) - buttons[14], double(buttons[11]) - buttons[12],
        axes[2], axes[3]};
      const double dt = std::min(0.1, std::chrono::duration<double>(elapsed).count());
      for (size_t i = 0; i < angles_.size(); ++i) {
        if (std::abs(input[i]) > deadzone_) {
          angles_[i] = std::clamp(angles_[i] + 0.5 * input[i] * dt, -1.0, 1.0);
        }
      }
    }
    publish(speed);
  }

  // speed: left screw [rad/s], the right screw turns the other way.
  void publish(double speed)
  {
    ActuatorCmd cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "teleop";
    cmd.units_cmd.resize(num_units_);
    for (size_t i = 0; i < num_units_; ++i) {
      auto & unit = cmd.units_cmd[i];
      unit.unit_id = static_cast<uint8_t>(i);
      unit.screw_velocities = {speed, -speed};
      // The tail has no following joint pair.
      if (i + 1 < num_units_ && i < kMaxControlledJoints) {
        unit.joint_positions = {angles_[2 * i], angles_[2 * i + 1]};
      }
    }
    pub_->publish(cmd);
  }

  const double deadzone_;
  std::mutex mutex_;
  Mode mode_{Mode::Active};
  std::optional<Clock::time_point> last_input_;
  size_t num_units_{0};  // 0 until the robot description is there
  std::array<double, 2 * kMaxControlledJoints> angles_{};  // yaw, pitch of each joint [rad]
  amphix::RobotLayoutSubscription layout_sub_;
  rclcpp::Publisher<ActuatorCmd>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Subscription<Joy>::SharedPtr sub_;
};
}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ActuatorTeleop>();
  auto context = node->get_node_base_interface()->get_context();
  auto handle = context->add_pre_shutdown_callback([node]() {node->stopBeforeShutdown();});
  rclcpp::spin(node);
  rclcpp::shutdown();
  context->remove_pre_shutdown_callback(handle);
  return 0;
}
