#include "asr_sdm_head_following_control/front_unit_following_controller_3d.hpp"
#include "asr_sdm_kinematic_dynamic_model/asr_sdm_kinematic_model.hpp"

#include <pinocchio/algorithm/joint-configuration.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using BodyModel = amphix::AsrSdmKinematicModel;

constexpr double kTolerance = 1.0e-6;
constexpr double kVelocityTolerance = 1.0e-6;

asr_sdm_control_msgs::msg::RobotCommand makeRobotCommand(
  double linear_velocity, double pitch_rate, double yaw_rate)
{
  asr_sdm_control_msgs::msg::RobotCommand cmd;
  cmd.vel.linear.x = linear_velocity;
  cmd.vel.angular.y = pitch_rate;
  cmd.vel.angular.z = yaw_rate;
  return cmd;
}

Eigen::Vector3d toEigen(const amphix::Vec3 & v)
{
  return Eigen::Vector3d(v.x, v.y, v.z);
}

Eigen::Matrix3d toEigen(const amphix::Mat3 & m)
{
  Eigen::Matrix3d out;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out(row, col) = m.v[static_cast<size_t>(row)][static_cast<size_t>(col)];
    }
  }
  return out;
}

BodyModel::JointVector toEigen(const std::vector<double> & theta)
{
  BodyModel::JointVector out(static_cast<Eigen::Index>(theta.size()));
  for (size_t i = 0; i < theta.size(); ++i) {
    out[static_cast<int>(i)] = theta[i];
  }
  return out;
}

amphix::AsrSdmKinematicModelParameters makeModelParameters(size_t num_links)
{
  amphix::AsrSdmKinematicModelParameters params;
  params.num_links = num_links;
  params.link_length = 0.25;
  params.link_mass = 1.5;
  params.link_radius = 0.05;
  params.joint_limit = 1.5707963267948966;
  params.joint_velocity_limit = 2.0;
  return params;
}

amphix::FrontUnitController3DParameters makeControllerParameters(
  const amphix::AsrSdmKinematicModelParameters & model_params)
{
  amphix::FrontUnitController3DParameters params;
  params.num_links = model_params.num_links;
  params.link_length = model_params.link_length;
  params.joint_rate_limit = 2.0;
  params.joint_limit = 1.5707963267948966;
  params.max_curvature = 1.2;
  params.curvature_velocity_epsilon = 1.0e-6;
  params.damping = 0.02;
  return params;
}

Eigen::VectorXd configurationFor(const BodyModel & body_model, const amphix::SimulationState3D & state)
{
  return body_model.toConfiguration(
    toEigen(state.head_position), toEigen(state.head_frame), toEigen(state.joints.theta));
}

double maxPointError(
  const std::vector<amphix::Vec3> & expected, const std::vector<Eigen::Vector3d> & actual)
{
  if (expected.size() != actual.size()) {
    throw std::runtime_error("body point count mismatch");
  }
  double error = 0.0;
  for (size_t point = 0; point < expected.size(); ++point) {
    error = std::max(error, (toEigen(expected[point]) - actual[point]).norm());
  }
  return error;
}

double maxFrameError(
  const std::vector<amphix::Mat3> & expected, const std::vector<Eigen::Matrix3d> & actual)
{
  if (expected.size() != actual.size()) {
    throw std::runtime_error("link count mismatch");
  }
  double error = 0.0;
  for (size_t link = 0; link < expected.size(); ++link) {
    error = std::max(error, (toEigen(expected[link]) - actual[link]).cwiseAbs().maxCoeff());
  }
  return error;
}

amphix::Mat3 randomFrame(std::mt19937 & rng)
{
  std::normal_distribution<double> normal(0.0, 1.0);
  Eigen::Quaterniond orientation(normal(rng), normal(rng), normal(rng), normal(rng));
  if (orientation.norm() < 1.0e-6) {
    orientation = Eigen::Quaterniond::Identity();
  }
  orientation.normalize();

  const Eigen::Matrix3d rotation = orientation.toRotationMatrix();
  amphix::Mat3 out{};
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out.v[static_cast<size_t>(row)][static_cast<size_t>(col)] = rotation(row, col);
    }
  }
  return out;
}

void printModelSummary(const BodyModel & body_model)
{
  const auto & model = body_model.model();
  std::printf(
    "model \"%s\": njoints=%d nq=%d nv=%d nframes=%d\n", model.name.c_str(), model.njoints,
    model.nq, model.nv, static_cast<int>(model.nframes));
  for (pinocchio::JointIndex id = 1; id < static_cast<pinocchio::JointIndex>(model.njoints); ++id) {
    std::printf(
      "  joint %2zu %-16s parent=%-2zu nq=%d nv=%d idx_q=%d idx_v=%d\n", static_cast<size_t>(id),
      model.names[id].c_str(), static_cast<size_t>(model.parents[id]), model.joints[id].nq(),
      model.joints[id].nv(), model.joints[id].idx_q(), model.joints[id].idx_v());
  }
  double total_mass = 0.0;
  for (const auto & inertia : model.inertias) {
    total_mass += inertia.mass();
  }
  std::printf("  total mass = %.4f kg\n", total_mass);
}

bool checkRandomConfigurations(BodyModel & body_model)
{
  std::mt19937 rng(20260810);
  std::uniform_real_distribution<double> position(-3.0, 3.0);
  std::uniform_real_distribution<double> angle(-1.5, 1.5);

  double point_error = 0.0;
  double frame_error = 0.0;

  for (int trial = 0; trial < 5000; ++trial) {
    const amphix::Vec3 head_position{position(rng), position(rng), position(rng)};
    const amphix::Mat3 head_frame = randomFrame(rng);
    std::vector<double> theta(body_model.numJointDofs());
    for (auto & value : theta) {
      value = angle(rng);
    }

    const auto expected_frames = amphix::linkFrames(head_frame, theta);
    const auto expected_axes = amphix::linkAxes(expected_frames);
    const auto expected_points =
      amphix::bodyPoints(head_position, expected_axes, body_model.parameters().link_length);

    body_model.updateKinematics(
      body_model.toConfiguration(toEigen(head_position), toEigen(head_frame), toEigen(theta)));

    point_error =
      std::max(point_error, maxPointError(expected_points, body_model.computeBodyPoints()));
    frame_error =
      std::max(frame_error, maxFrameError(expected_frames, body_model.computeLinkFrames()));
  }

  std::printf(
    "random configurations : max body-point error = %.3e m, max link-frame error = %.3e\n",
    point_error, frame_error);
  return point_error < kTolerance && frame_error < kTolerance;
}

bool checkControllerRollout(BodyModel & body_model)
{
  const amphix::FrontUnitFollowingController3D controller(
    makeControllerParameters(body_model.parameters()));
  amphix::SimulationState3D state = controller.makeInitialState();

  const double dt = 0.02;
  double point_error = 0.0;
  double frame_error = 0.0;

  for (int step = 0; step < 3000; ++step) {
    const double t = step * dt;
    const auto cmd = makeRobotCommand(0.12, 0.30 * std::sin(0.7 * t), 0.30 * std::cos(0.4 * t));
    controller.step(cmd, dt, state);

    body_model.updateKinematics(configurationFor(body_model, state));
    point_error =
      std::max(point_error, maxPointError(state.body_points, body_model.computeBodyPoints()));
    frame_error =
      std::max(frame_error, maxFrameError(state.link_frames, body_model.computeLinkFrames()));
  }

  std::printf(
    "controller rollout    : max body-point error = %.3e m, max link-frame error = %.3e\n",
    point_error, frame_error);
  return point_error < kTolerance && frame_error < kTolerance;
}

bool checkVelocityMapping(BodyModel & body_model)
{
  const amphix::FrontUnitFollowingController3D controller(
    makeControllerParameters(body_model.parameters()));
  amphix::SimulationState3D state = controller.makeInitialState();

  const double dt = 0.01;
  const double finite_difference_step = 1.0e-6;
  double jacobian_error = 0.0;
  double propagation_error = 0.0;

  for (int step = 0; step < 200; ++step) {
    const double t = step * dt;
    const auto cmd = makeRobotCommand(0.12, 0.25 * std::sin(0.9 * t), 0.25 * std::cos(0.5 * t));
    const amphix::JointVelocity3D joint_velocity = controller.step(cmd, dt, state);
    const auto limited_cmd = controller.limitCommand(cmd);

    const Eigen::VectorXd q = configurationFor(body_model, state);
    const Eigen::VectorXd v = body_model.toVelocity(
      limited_cmd.vel.linear.x, limited_cmd.vel.angular.y, limited_cmd.vel.angular.z,
      toEigen(joint_velocity.theta_dot));

    body_model.updateKinematics(q);
    const auto points_at_q = body_model.computeBodyPoints();
    const Eigen::VectorXd q_next =
      pinocchio::integrate(body_model.model(), q, Eigen::VectorXd(finite_difference_step * v));
    body_model.updateKinematics(q_next);
    const auto points_at_q_next = body_model.computeBodyPoints();

    body_model.updateKinematics(q, v);
    for (size_t point = 0; point < body_model.numPoints(); ++point) {
      const Eigen::Vector3d numerical =
        (points_at_q_next[point] - points_at_q[point]) / finite_difference_step;

      propagation_error = std::max(
        propagation_error, (body_model.bodyPointVelocity(point) - numerical).norm());

      const Eigen::Vector3d from_jacobian =
        (body_model.bodyPointJacobian(q, point) * v).head<3>();
      jacobian_error = std::max(jacobian_error, (from_jacobian - numerical).norm());
    }
  }

  std::printf(
    "velocity mapping      : max forward-kinematics error = %.3e m/s, max Jacobian error = %.3e m/s\n",
    propagation_error, jacobian_error);
  return propagation_error < kVelocityTolerance && jacobian_error < kVelocityTolerance;
}

bool checkJointLimitIntegration(size_t num_links)
{
  auto params = makeModelParameters(num_links);
  params.joint_limit = 0.1;
  BodyModel body_model(params);

  Eigen::VectorXd q = body_model.neutralConfiguration();
  const BodyModel::JointVector theta_dot =
    BodyModel::JointVector::Constant(static_cast<Eigen::Index>(body_model.numJointDofs()), 1.0);
  const Eigen::VectorXd v = body_model.toVelocity(0.0, 0.0, 0.0, theta_dot);
  for (int step = 0; step < 100; ++step) {
    q = body_model.integrateConfiguration(q, v, 0.02);
  }

  Eigen::Vector3d head_position;
  Eigen::Matrix3d head_frame;
  BodyModel::JointVector theta;
  body_model.fromConfiguration(q, head_position, head_frame, theta);

  const double max_angle = theta.cwiseAbs().maxCoeff();
  std::printf(
    "joint limit integration: max articulation angle = %.6f rad, limit = %.6f rad\n",
    max_angle, params.joint_limit);
  return max_angle <= params.joint_limit + kTolerance;
}

void printDynamicsSample(BodyModel & body_model)
{
  const Eigen::VectorXd q = body_model.neutralConfiguration();
  const Eigen::MatrixXd mass_matrix = body_model.massMatrix(q);
  const Eigen::VectorXd gravity = body_model.gravityTorque(q);
  std::printf(
    "dynamics at neutral   : M is %ldx%ld, trace = %.4f, |g| = %.4f\n", mass_matrix.rows(),
    mass_matrix.cols(), mass_matrix.trace(), gravity.norm());
}

bool checkBody(size_t num_links)
{
  BodyModel body_model(makeModelParameters(num_links));

  printModelSummary(body_model);

  bool ok = true;
  ok = checkRandomConfigurations(body_model) && ok;
  ok = checkControllerRollout(body_model) && ok;
  ok = checkVelocityMapping(body_model) && ok;
  ok = checkJointLimitIntegration(num_links) && ok;
  printDynamicsSample(body_model);
  return ok;
}

template<typename Body, typename Parameters>
bool rejects(const Parameters & params)
{
  try {
    Body body(params);
  } catch (const std::invalid_argument &) {
    return true;
  }
  return false;
}

/// A body needs at least one joint.
bool checkTooFewLinks()
{
  bool ok = true;
  for (const size_t num_links : {0, 1}) {
    const auto model_params = makeModelParameters(num_links);
    ok = rejects<BodyModel>(model_params) && ok;
    ok = rejects<amphix::FrontUnitFollowingController3D>(
      makeControllerParameters(model_params)) && ok;
  }
  std::printf("too few links         : %s\n", ok ? "rejected" : "ACCEPTED");
  return ok;
}

}  // namespace

int main()
{
  bool ok = checkTooFewLinks();
  // The robot has 4 links; the others check that the dimensions follow from num_links.
  for (const size_t num_links : {4, 2, 7}) {
    std::printf("--- %zu links\n", num_links);
    ok = checkBody(num_links) && ok;
  }

  std::printf("%s\n", ok ? "ALL CHECKS PASSED" : "CHECKS FAILED");
  return ok ? 0 : 1;
}
