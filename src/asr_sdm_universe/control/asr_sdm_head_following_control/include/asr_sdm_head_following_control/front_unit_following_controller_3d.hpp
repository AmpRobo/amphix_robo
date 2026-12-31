#ifndef FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_
#define FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_

#include "asr_sdm_control_msgs/msg/robot_command.hpp"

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

struct Vec3
{
  double x;
  double y;
  double z;
};

struct Vec2
{
  double x;
  double y;
};

struct Mat3
{
  double v[3][3];
};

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
  Vec3 head_position{0.0, 0.0, 0.0};
  Mat3 head_frame{};
  JointState3D joints{};
  std::vector<Mat3> link_frames;
  std::vector<Vec3> link_axes;
  std::vector<Vec3> body_points;
};

Vec3 operator+(const Vec3 & a, const Vec3 & b);
Vec3 operator-(const Vec3 & a, const Vec3 & b);
Vec3 operator*(double s, const Vec3 & a);
Vec3 operator*(const Vec3 & a, double s);
Vec3 operator/(const Vec3 & a, double s);

double dot(const Vec3 & a, const Vec3 & b);
Vec3 cross(const Vec3 & a, const Vec3 & b);
double norm(const Vec3 & a);
Vec3 normalize(const Vec3 & a);
Vec3 projectPerpendicular(const Vec3 & value, const Vec3 & axis);
Vec3 column(const Mat3 & m, size_t j);
Mat3 fromColumns(const Vec3 & c0, const Vec3 & c1, const Vec3 & c2);
Mat3 identityFrame();
Mat3 multiply(const Mat3 & a, const Mat3 & b);
Vec3 multiply(const Mat3 & m, const Vec3 & a);
Mat3 rotationY(double angle);
Mat3 rotationZ(double angle);
Mat3 frameFromAxis(const Vec3 & axis);
Mat3 orthonormalize(const Mat3 & frame);
double headPitch(const Mat3 & frame);
// Convert command pitch/yaw Euler rates (R = Rz(yaw)·Ry(pitch)) to the head-frame angular
// velocity (x, y, z), including the roll-cancelling x component when the head is pitched.
Vec3 headBodyAngularVelocity(double pitch_rate, double yaw_rate, const Mat3 & frame);

std::vector<Mat3> linkFrames(const Mat3 & head_frame, const std::vector<double> & theta);
std::vector<Vec3> linkAxes(const std::vector<Mat3> & frames);
std::vector<Vec3> bodyPoints(
  const Vec3 & head_point, const std::vector<Vec3> & axes, double link_length);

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
    const Mat3 & frame, double upstreamPitch, Vec3 & jp, Vec3 & jy);
  Vec2 computePitchYawRateReference(
    const Mat3 & downstreamFrame, double upstreamPitch,
    const Vec3 & downstreamAxis, const Vec3 & frontJointVel,
    const Vec3 & upstreamOmega, double lambda) const;

  FrontUnitController3DParameters params_;
};

}  // namespace amphix

#endif  // FRONT_UNIT_FOLLOWING_CONTROLLER_3D_HPP_
