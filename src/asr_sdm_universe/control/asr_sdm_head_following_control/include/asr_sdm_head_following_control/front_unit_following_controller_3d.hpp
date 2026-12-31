#ifndef FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_
#define FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_

#include "asr_sdm_control_msgs/msg/robot_command.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace amphix
{

// The number of links is configured (kinematic_controller.num_links of asr_sdm_control_manager).
// Every other dimension of the body follows from it.
constexpr size_t kMinNumLinks = 2;

constexpr size_t jointCount(size_t num_links)
{
  return num_links - 1;
}

constexpr size_t bodyPointCount(size_t num_links)
{
  return num_links + 1;
}

constexpr size_t jointDofCount(size_t num_links)
{
  return 2 * jointCount(num_links);
}

// Each physical serial joint pair is yaw first, then pitch.
constexpr size_t yawIndex(size_t joint)
{
  return 2 * joint;
}

constexpr size_t pitchIndex(size_t joint)
{
  return 2 * joint + 1;
}

struct JointState3D
{
  // theta[2*j] = yaw, theta[2*j + 1] = pitch
  std::vector<double> theta;
};

struct JointVelocity3D
{
  // theta_dot[2*j] = yaw rate, theta_dot[2*j + 1] = pitch rate
  std::vector<double> theta_dot;
};

struct FrontUnitController3DParameters
{
  size_t num_links = 0;  // has to be set, at least kMinNumLinks
  double link_length;
  double joint_rate_limit;
  double joint_limit;
  double max_curvature;
  double curvature_velocity_epsilon;
  double damping = 0.02;         // 阻尼最小二乘的 λ (8.40)
  double min_linear_velocity = 0.0;
  double max_linear_velocity = 1.0;
  double min_pitch_rate = -0.5;
  double max_pitch_rate = 0.5;
  double min_yaw_rate = -0.5;
  double max_yaw_rate = 0.5;
};

// Sized by FrontUnitFollowingController3D::makeInitialState().
struct SimulationState3D
{
  double time{0.0};
  Eigen::Vector3d head_position = Eigen::Vector3d::Zero();
  Eigen::Matrix3d head_frame = Eigen::Matrix3d::Zero();
  JointState3D joints{};
  std::vector<Eigen::Matrix3d> link_frames;
  std::vector<Eigen::Vector3d> link_axes;
  std::vector<Eigen::Vector3d> body_points;
};

// Unit vector along a, or the x axis if a is too short to have a direction.
Eigen::Vector3d normalize(const Eigen::Vector3d & a);
Eigen::Vector3d projectPerpendicular(const Eigen::Vector3d & value, const Eigen::Vector3d & axis);
Eigen::Matrix3d rotationY(double angle);
Eigen::Matrix3d rotationZ(double angle);
Eigen::Matrix3d frameFromAxis(const Eigen::Vector3d & axis);
Eigen::Matrix3d orthonormalize(const Eigen::Matrix3d & frame);
double headPitch(const Eigen::Matrix3d & frame);
// Convert command pitch/yaw Euler rates (R = Rz(yaw)·Ry(pitch)) to the head-frame angular
// velocity (x, y, z), including the roll-cancelling x component when the head is pitched.
Eigen::Vector3d headBodyAngularVelocity(
  double pitch_rate, double yaw_rate, const Eigen::Matrix3d & frame);

std::vector<Eigen::Matrix3d> linkFrames(
  const Eigen::Matrix3d & head_frame, const std::vector<double> & theta);
std::vector<Eigen::Vector3d> linkAxes(const std::vector<Eigen::Matrix3d> & frames);
std::vector<Eigen::Vector3d> bodyPoints(
  const Eigen::Vector3d & head_point, const std::vector<Eigen::Vector3d> & axes,
  double link_length);

double saturate(double value, double limit);

class FrontUnitFollowingController3D
{
public:
  // Throws std::invalid_argument if params.num_links is less than kMinNumLinks.
  explicit FrontUnitFollowingController3D(const FrontUnitController3DParameters & params);

  SimulationState3D makeInitialState() const;
  asr_sdm_control_msgs::msg::RobotCommand toHeadFollowingCommand(
    const asr_sdm_control_msgs::msg::RobotCommand & cmd) const;
  // pitch is retained for existing callers; angular limiting uses commanded rates directly.
  asr_sdm_control_msgs::msg::RobotCommand limitCommand(
    const asr_sdm_control_msgs::msg::RobotCommand & cmd, double pitch = 0.0) const;
  JointVelocity3D computeJointVelocity(
    const asr_sdm_control_msgs::msg::RobotCommand & cmd, const SimulationState3D & state) const;
  JointVelocity3D step(
    const asr_sdm_control_msgs::msg::RobotCommand & cmd, double dt, SimulationState3D & state) const;

private:
  static void pitchYawJacobianColumns(
    const Eigen::Matrix3d & frame, double upstreamPitch, Eigen::Vector3d & jp, Eigen::Vector3d & jy);
  Eigen::Vector2d computePitchYawRateReference(
    const Eigen::Matrix3d & downstreamFrame, double upstreamPitch,
    const Eigen::Vector3d & downstreamAxis, const Eigen::Vector3d & frontJointVel,
    const Eigen::Vector3d & upstreamOmega, double lambda) const;

  FrontUnitController3DParameters params_;
};

}  // namespace amphix

#endif  // FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_
