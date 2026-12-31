#include "asr_sdm_head_following_control/front_unit_following_controller_3d.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace amphix
{

Vec3 operator+(const Vec3 & a, const Vec3 & b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 operator-(const Vec3 & a, const Vec3 & b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 operator*(double s, const Vec3 & a)
{
  return {s * a.x, s * a.y, s * a.z};
}

Vec3 operator*(const Vec3 & a, double s)
{
  return s * a;
}

Vec3 operator/(const Vec3 & a, double s)
{
  return {a.x / s, a.y / s, a.z / s};
}

double dot(const Vec3 & a, const Vec3 & b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross(const Vec3 & a, const Vec3 & b)
{
  return {
    a.y * b.z - a.z * b.y,
    a.z * b.x - a.x * b.z,
    a.x * b.y - a.y * b.x};
}

double norm(const Vec3 & a)
{
  return std::sqrt(dot(a, a));
}

Vec3 normalize(const Vec3 & a)
{
  const double n = norm(a);
  if (n < 1.0e-6) {
    return {1.0, 0.0, 0.0};
  }
  return a / n;
}

Vec3 projectPerpendicular(const Vec3 & value, const Vec3 & axis)
{
  return value - axis * dot(axis, value);
}

Vec3 column(const Mat3 & m, size_t j)
{
  return {m.v[0][j], m.v[1][j], m.v[2][j]};
}

Mat3 fromColumns(const Vec3 & c0, const Vec3 & c1, const Vec3 & c2)
{
  return {{{c0.x, c1.x, c2.x}, {c0.y, c1.y, c2.y}, {c0.z, c1.z, c2.z}}};
}

Mat3 identityFrame()
{
  return fromColumns({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0});
}

Mat3 multiply(const Mat3 & a, const Mat3 & b)
{
  Mat3 out{};
  for (size_t i = 0; i < 3; ++i) {
    for (size_t j = 0; j < 3; ++j) {
      for (size_t k = 0; k < 3; ++k) {
        out.v[i][j] += a.v[i][k] * b.v[k][j];
      }
    }
  }
  return out;
}

Vec3 multiply(const Mat3 & m, const Vec3 & a)
{
  return {
    m.v[0][0] * a.x + m.v[0][1] * a.y + m.v[0][2] * a.z,
    m.v[1][0] * a.x + m.v[1][1] * a.y + m.v[1][2] * a.z,
    m.v[2][0] * a.x + m.v[2][1] * a.y + m.v[2][2] * a.z};
}

Mat3 rotationY(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {{{c, 0.0, s}, {0.0, 1.0, 0.0}, {-s, 0.0, c}}};
}

Mat3 rotationZ(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {{{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}}};
}

Mat3 frameFromAxis(const Vec3 & axis)
{
  const Vec3 ex = normalize(axis);
  const Vec3 reference = std::abs(dot(ex, {0.0, 0.0, 1.0})) > 0.92 ? Vec3{0.0, 1.0, 0.0} :
                                                                   Vec3{0.0, 0.0, 1.0};
  const Vec3 ey = normalize(cross(reference, ex));
  const Vec3 ez = cross(ex, ey);
  return fromColumns(ex, ey, ez);
}

Mat3 orthonormalize(const Mat3 & frame)
{
  const Vec3 ex = normalize(column(frame, 0));
  Vec3 ey = projectPerpendicular(column(frame, 1), ex);
  if (norm(ey) < 1.0e-6) {
    return frameFromAxis(ex);
  }

  ey = normalize(ey);
  const Vec3 ez = cross(ex, ey);
  return fromColumns(ex, ey, ez);
}

double headPitch(const Mat3 & frame)
{
  return std::atan2(-frame.v[2][0], std::hypot(frame.v[0][0], frame.v[1][0]));
}

Vec3 headBodyAngularVelocity(double pitch_rate, double yaw_rate, const Mat3 & frame)
{
  // pitch_rate / yaw_rate are Euler rates of R = Rz(yaw)·Ry(pitch): the planner's yaw_dot /
  // pitch_dot, and the states the MPC predicts (ẋ_yaw = u_z, ẋ_pitch = u_y). The head twist is
  // a body-frame quantity: ω_body = Ryᵀ(pitch)·[0,0,ψ̇] + [0,θ̇,0] = (-ψ̇·sin p, θ̇, ψ̇·cos p).
  // Using (0, θ̇, ψ̇) instead gives a world yaw rate of only ψ̇·cos p (less than the MPC
  // predicts) and lets roll drift away from zero whenever the head is pitched.
  const double pitch = headPitch(frame);
  return {-yaw_rate * std::sin(pitch), pitch_rate, yaw_rate * std::cos(pitch)};
}

std::vector<Mat3> linkFrames(const Mat3 & head_frame, const std::vector<double> & theta)
{
  const size_t num_joints = theta.size() / 2;
  std::vector<Mat3> frames(num_joints + 1);
  frames[0] = head_frame;
  for (size_t i = 0; i < num_joints; ++i) {
    frames[i + 1] =
      multiply(multiply(frames[i], rotationZ(-theta[yawIndex(i)])), rotationY(-theta[pitchIndex(i)]));
  }
  return frames;
}

std::vector<Vec3> linkAxes(const std::vector<Mat3> & frames)
{
  std::vector<Vec3> axes(frames.size());
  for (size_t i = 0; i < frames.size(); ++i) {
    axes[i] = column(frames[i], 0);
  }
  return axes;
}

std::vector<Vec3> bodyPoints(
  const Vec3 & head_point, const std::vector<Vec3> & axes, double link_length)
{
  std::vector<Vec3> points(bodyPointCount(axes.size()));
  points[0] = head_point;
  for (size_t i = 0; i < axes.size(); ++i) {
    points[i + 1] = points[i] - link_length * axes[i];
  }
  return points;
}

double saturate(double value, double limit)
{
  return std::max(-limit, std::min(value, limit));
}

FrontUnitFollowingController3D::FrontUnitFollowingController3D(
  const FrontUnitController3DParameters & params)
: params_(params)
{
  if (params_.num_links < kMinNumLinks) {
    throw std::invalid_argument(
            "num_links must be at least " + std::to_string(kMinNumLinks) + ", got " +
            std::to_string(params_.num_links));
  }
}

SimulationState3D FrontUnitFollowingController3D::makeInitialState() const
{
  SimulationState3D state;
  state.time = 0.0;
  state.head_position = {0.0, 0.0, 0.0};
  state.head_frame = identityFrame();
  state.joints.theta.assign(jointDofCount(params_.num_links), 0.0);
  state.link_frames = linkFrames(state.head_frame, state.joints.theta);
  state.link_axes = linkAxes(state.link_frames);
  state.body_points = bodyPoints(state.head_position, state.link_axes, params_.link_length);
  return state;
}

asr_sdm_control_msgs::msg::RobotCommand FrontUnitFollowingController3D::toHeadFollowingCommand(
  const asr_sdm_control_msgs::msg::RobotCommand & cmd) const
{
  asr_sdm_control_msgs::msg::RobotCommand head_cmd = cmd;

  // Head-following command from cmd.vel: forward along head x, pitch about y,
  // yaw about z. Linear is world-frame velocity; angular.y/z are planned rates.
  const double v_forward = std::hypot(
    cmd.vel.linear.x, cmd.vel.linear.y, cmd.vel.linear.z);
  head_cmd.vel.linear.x = std::clamp(
    v_forward, params_.min_linear_velocity, params_.max_linear_velocity);
  head_cmd.vel.linear.y = 0.0;
  head_cmd.vel.linear.z = 0.0;
  head_cmd.vel.angular.x = 0.0;
  head_cmd.vel.angular.y = std::clamp(
    cmd.vel.angular.y, params_.min_pitch_rate, params_.max_pitch_rate);
  head_cmd.vel.angular.z = std::clamp(
    cmd.vel.angular.z, params_.min_yaw_rate, params_.max_yaw_rate);
  return head_cmd;
}

asr_sdm_control_msgs::msg::RobotCommand FrontUnitFollowingController3D::limitCommand(
  const asr_sdm_control_msgs::msg::RobotCommand & cmd, double pitch) const
{
  asr_sdm_control_msgs::msg::RobotCommand limited_cmd = cmd;
  // Match the MPC path-curvature measure: sqrt(ωp² + cos²(pitch)·ωy²).
  // Using hypot(ωp, ωy) over-penalizes yaw when pitched and forces unnecessary
  // speed-ups that overshoot the reference during 3D turns.
  const double cp = std::cos(pitch);
  const double omega = std::sqrt(
    cmd.vel.angular.y * cmd.vel.angular.y +
    cp * cp * cmd.vel.angular.z * cmd.vel.angular.z);
  if (omega < 1.0e-6) {
    return limited_cmd;
  }

  const double max_curvature = std::max(0.0, params_.max_curvature);
  if (max_curvature < 1.0e-12) {
    limited_cmd.vel.angular.y = 0.0;
    limited_cmd.vel.angular.z = 0.0;
    return limited_cmd;
  }

  // κ = ω / v. Prefer raising speed so the commanded turn stays feasible; only
  // scale angular rates when even vmax cannot support the requested curvature.
  const double v_abs = std::abs(cmd.vel.linear.x);
  const double omega_limit = max_curvature * v_abs;
  if (omega <= omega_limit) {
    return limited_cmd;
  }

  // Prefer raising speed so commanded turn rates stay feasible. Cap the boost so
  // we do not sprint far ahead of the timed reference on gentle segments.
  const double v_cap = std::min(
    params_.max_linear_velocity, std::max(v_abs * 1.6, v_abs + 0.20));
  const double v_needed = omega / max_curvature;
  if (v_needed <= v_cap) {
    limited_cmd.vel.linear.x = std::clamp(
      v_needed, params_.min_linear_velocity, params_.max_linear_velocity);
    return limited_cmd;
  }

  limited_cmd.vel.linear.x = std::clamp(
    v_cap, params_.min_linear_velocity, params_.max_linear_velocity);
  const double omega_at_cap = max_curvature * limited_cmd.vel.linear.x;
  const double scale = omega_at_cap / omega;
  limited_cmd.vel.angular.y *= scale;
  limited_cmd.vel.angular.z *= scale;
  return limited_cmd;
}

void FrontUnitFollowingController3D::pitchYawJacobianColumns(
  const Mat3 & frame, double upstreamPitch, Vec3 & jp, Vec3 & jy)
{
  jp = column(frame, 1);
  jy = std::sin(upstreamPitch) * column(frame, 0) + std::cos(upstreamPitch) * column(frame, 2);
}

Vec2 FrontUnitFollowingController3D::computePitchYawRateReference(
  const Mat3 & downstreamFrame, double upstreamPitch,
  const Vec3 & downstreamAxis, const Vec3 & frontJointVel,
  const Vec3 & upstreamOmega, double lambda) const
{
  // (8.37) 俯仰/偏航瞬时关节轴
  Vec3 jp, jy;
  pitchYawJacobianColumns(downstreamFrame, upstreamPitch, jp, jy);

  // (8.38) P⊥ = I − b bᵀ 投影算子
  auto Pperp = [&](const Vec3 & v) { return v - downstreamAxis * dot(downstreamAxis, v); };

  // (8.36) 期望垂直角速度 ω⊥_d = (2/L) b × ṗ_{j(i-1)}
  const Vec3 omegaPerpDes = (2.0 / params_.link_length) * cross(downstreamAxis, frontJointVel);

  // (8.39) RHS = ω⊥_d − P⊥·ω_{i-1}  无轴对齐反馈项
  const Vec3 rhs = omegaPerpDes - Pperp(upstreamOmega);

  // A = [P⊥·jp  P⊥·jy] (3×2)
  const Vec3 a0 = Pperp(jp);
  const Vec3 a1 = Pperp(jy);

  // (8.40) 阻尼最小二乘 q̇ = (AᵀA + λ²I)⁻¹ Aᵀ·RHS
  const double a00 = dot(a0, a0) + lambda * lambda;
  const double a01 = dot(a0, a1);
  const double a11 = dot(a1, a1) + lambda * lambda;
  const double b0 = dot(a0, rhs);
  const double b1 = dot(a1, rhs);
  const double det = a00 * a11 - a01 * a01;
  if (std::abs(det) < 1e-12) {
    return {0.0, 0.0};
  }

  const double pitchRate = (a11 * b0 - a01 * b1) / det;
  const double yawRate = (-a01 * b0 + a00 * b1) / det;
  return {pitchRate, yawRate};
}

JointVelocity3D FrontUnitFollowingController3D::computeJointVelocity(
  const asr_sdm_control_msgs::msg::RobotCommand & cmd, const SimulationState3D & state) const
{
  const size_t num_links = params_.num_links;
  const size_t num_dofs = jointDofCount(num_links);
  if (state.joints.theta.size() != num_dofs) {
    throw std::invalid_argument(
            "state has " + std::to_string(state.joints.theta.size()) + " joint angles, expected " +
            std::to_string(num_dofs));
  }

  const asr_sdm_control_msgs::msg::RobotCommand limited_cmd =
    limitCommand(cmd, headPitch(state.head_frame));
  JointVelocity3D output;
  output.theta_dot.assign(num_dofs, 0.0);
  const auto frames = linkFrames(state.head_frame, state.joints.theta);
  const auto axes = linkAxes(frames);
  const Vec3 head_axis = column(state.head_frame, 0);
  const Vec3 head_velocity = limited_cmd.vel.linear.x * head_axis;
  const Vec3 headOmega = multiply(state.head_frame, headBodyAngularVelocity(
    limited_cmd.vel.angular.y, limited_cmd.vel.angular.z, state.head_frame));

  std::vector<Vec3> jointPointVel(bodyPointCount(num_links));
  std::vector<Vec3> linkOmega(num_links);
  jointPointVel[0] = head_velocity;
  linkOmega[0] = headOmega;
  jointPointVel[1] = jointPointVel[0] - params_.link_length * cross(linkOmega[0], axes[0]);

  for (size_t j = 0; j < jointCount(num_links); ++j) {
    const size_t ds = j + 1;
    const Vec2 rate = computePitchYawRateReference(
      frames[ds], state.joints.theta[pitchIndex(j)], axes[ds],
      jointPointVel[j + 1], linkOmega[j], params_.damping);
    const double pitchRate = saturate(rate.x, params_.joint_rate_limit);
    const double yawRate = saturate(rate.y, params_.joint_rate_limit);
    output.theta_dot[pitchIndex(j)] = -pitchRate;
    output.theta_dot[yawIndex(j)] = -yawRate;

    Vec3 jp, jy;
    pitchYawJacobianColumns(frames[ds], state.joints.theta[pitchIndex(j)], jp, jy);
    linkOmega[ds] = linkOmega[j] + pitchRate * jp + yawRate * jy;
    if (ds < num_links) {
      jointPointVel[ds + 1] = jointPointVel[j + 1] -
        params_.link_length * cross(linkOmega[ds], axes[ds]);
    }
  }
  return output;
}

JointVelocity3D FrontUnitFollowingController3D::step(
  const asr_sdm_control_msgs::msg::RobotCommand & cmd, double dt, SimulationState3D & state) const
{
  const asr_sdm_control_msgs::msg::RobotCommand limited_cmd =
    limitCommand(cmd, headPitch(state.head_frame));
  const JointVelocity3D output = computeJointVelocity(limited_cmd, state);
  const double jointLimit = std::abs(params_.joint_limit);
  for (size_t joint = 0; joint < jointCount(params_.num_links); ++joint) {
    state.joints.theta[pitchIndex(joint)] = saturate(
      state.joints.theta[pitchIndex(joint)] + output.theta_dot[pitchIndex(joint)] * dt,
      jointLimit);
    state.joints.theta[yawIndex(joint)] = saturate(
      state.joints.theta[yawIndex(joint)] + output.theta_dot[yawIndex(joint)] * dt,
      jointLimit);
  }

  const Vec3 head_axis = column(state.head_frame, 0);
  const Vec3 head_velocity = limited_cmd.vel.linear.x * head_axis;
  state.head_position = state.head_position + head_velocity * dt;
  state.head_frame = orthonormalize(
    multiply(
      multiply(state.head_frame, rotationZ(limited_cmd.vel.angular.z * dt)),
      rotationY(limited_cmd.vel.angular.y * dt)));
  state.time += dt;
  state.link_frames = linkFrames(state.head_frame, state.joints.theta);
  state.link_axes = linkAxes(state.link_frames);
  state.body_points = bodyPoints(state.head_position, state.link_axes, params_.link_length);
  return output;
}


}  // namespace amphix
