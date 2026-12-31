#include "asr_sdm_body_model/body_model.hpp"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "asr_sdm_head_following_control/front_unit_following_controller_3d.hpp"

namespace amphix::body_model
{
namespace
{

double distanceTo(const std::vector<Vec3> & polyline, const Vec3 & p)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < polyline.size(); ++i) {
    const Vec3 a = polyline[i - 1];
    const Vec3 ab = polyline[i] - a;
    const double t = std::clamp((p - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
    best = std::min(best, (p - a - t * ab).norm());
  }
  return best;
}

Mat3 rotation(double yaw, double pitch)
{
  return (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(pitch, Vec3::UnitY()))
         .toRotationMatrix();
}

/// Head path: straight, then an arc to the left, then straight again.
std::vector<Vec3> bend(double before, double radius, double angle, double after, double spacing)
{
  std::vector<Vec3> way;
  const double arc = radius * angle;
  for (double s = 0.0; s <= before + arc + after + 1e-9; s += spacing) {
    if (s < before) {
      way.emplace_back(s, 0.0, 0.0);
      continue;
    }
    const double a = std::min((s - before) / radius, angle);
    const double rest = std::max(s - before - arc, 0.0);
    way.emplace_back(
      before + radius * std::sin(a) + rest * std::cos(a),
      radius * (1.0 - std::cos(a)) + rest * std::sin(a), 0.0);
  }
  return way;
}

amphix::Mat3 toController(const Mat3 & m)
{
  amphix::Mat3 out{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.v[r][c] = m(r, c);
    }
  }
  return out;
}

Vec3 fromController(const amphix::Vec3 & v) { return Vec3(v.x, v.y, v.z); }

FrontUnitController3DParameters controllerParams()
{
  FrontUnitController3DParameters p{};
  p.num_links = 4;
  p.link_length = 0.25;
  p.damping = 0.02;
  p.joint_rate_limit = 100.0;
  p.joint_limit = 1.5707963;
  p.max_curvature = 100.0;
  return p;
}

TEST(BodyModel, StraightBodyHasTheLengthsOfTheRobot)
{
  const BodyModel model;
  EXPECT_NEAR(model.params().rearLength(), 1.083, 1e-9);
  const std::vector<Vec3> corners =
    model.corners(Vec3(1.0, 2.0, 3.0), Mat3::Identity(), JointAngles(6, 0.0));
  ASSERT_EQ(corners.size(), 8U);
  EXPECT_TRUE(corners.front().isApprox(Vec3(1.1, 2.0, 3.0), 1e-9));
  EXPECT_TRUE(corners.back().isApprox(Vec3(1.0 - 1.083, 2.0, 3.0), 1e-9));
}

TEST(BodyModel, HeadFrameHasNoRoll)
{
  const Mat3 frame = headFrame(rotation(0.7, -0.3).col(0) * 2.0);
  EXPECT_TRUE(frame.isApprox(rotation(0.7, -0.3), 1e-9));
  EXPECT_NEAR(headFrame(Vec3::UnitZ()).determinant(), 1.0, 1e-9);
}

/// The joints turn the unit behind them. Yaw to the left swings the tail to the right.
TEST(BodyModel, JointsTurnTheUnitsBehindThem)
{
  BodyModelParams params;
  params.num_joints = 1;
  const BodyModel model(params);
  const std::vector<Vec3> yaw =
    model.corners(Vec3::Zero(), Mat3::Identity(), {M_PI / 2.0, 0.0});
  EXPECT_TRUE(yaw[1].isApprox(Vec3(-0.216, 0.0, 0.0), 1e-9));
  EXPECT_TRUE(yaw[2].isApprox(Vec3(-0.216, -0.038, 0.0), 1e-9));
  EXPECT_TRUE(yaw[3].isApprox(Vec3(-0.216, -0.265, 0.0), 1e-9));
  const std::vector<Vec3> pitch =
    model.corners(Vec3::Zero(), Mat3::Identity(), {0.0, M_PI / 2.0});
  EXPECT_TRUE(pitch[2].isApprox(Vec3(-0.254, 0.0, 0.0), 1e-9));
  EXPECT_TRUE(pitch[3].isApprox(Vec3(-0.254, 0.0, 0.227), 1e-9));
}

/// Ends of the axes of the units, calculated from asr_sdm.urdf for the same pose and joint angles.
TEST(BodyModel, AgreesWithTheRobotDescription)
{
  const std::vector<Vec3> urdf = {
    {1.0050, 2.0021, 0.5011}, {0.8375, 1.9313, 0.4642}, {0.7476, 1.8681, 0.4341},
    {0.6185, 1.7552, 0.3635}, {0.5257, 1.7004, 0.3252}, {0.3639, 1.6214, 0.2804},
    {0.2710, 1.5584, 0.2564}, {0.1259, 1.4460, 0.2294}, {1.0905, 2.0383, 0.5199}};
  const BodyModel model;
  const std::vector<Vec3> corners = model.corners(
    Vec3(1.0, 2.0, 0.5), rotation(0.4, -0.2), {0.3, -0.2, -0.25, 0.15, 0.2, 0.1});
  for (const Vec3 & p : urdf) {
    EXPECT_LT(distanceTo(corners, p), 0.002) << p.transpose();
  }
  EXPECT_LT((corners.back() - urdf[7]).norm(), 0.002);
}

/// The rule of the joints has to be that of the controller, or the prediction is of another robot.
TEST(BodyModel, JointsFollowAsUnderTheController)
{
  const BodyModel model;
  const FrontUnitFollowingController3D controller(controllerParams());
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> angle(-0.6, 0.6);
  std::uniform_real_distribution<double> rate(-0.3, 0.3);
  for (int k = 0; k < 200; ++k) {
    const Mat3 frame = rotation(3.0 * angle(rng), angle(rng));
    SimulationState3D state = controller.makeInitialState();
    state.head_frame = toController(frame);
    JointAngles angles;
    for (double & theta : state.joints.theta) {
      theta = angle(rng);
      angles.push_back(-theta);
    }
    asr_sdm_control_msgs::msg::RobotCommand cmd;
    cmd.vel.linear.x = 0.4;
    cmd.vel.angular.y = rate(rng);
    cmd.vel.angular.z = rate(rng);
    const JointVelocity3D expected = controller.computeJointVelocity(cmd, state);
    const Vec3 omega = frame * fromController(headBodyAngularVelocity(
        cmd.vel.angular.y, cmd.vel.angular.z, state.head_frame));
    const JointAngles change = model.follow(frame, angles, 0.4 * frame.col(0), omega);
    for (std::size_t i = 0; i < change.size(); ++i) {
      EXPECT_NEAR(change[i], -expected.theta_dot[i], 1e-9) << "case " << k << " angle " << i;
    }
  }
}

/// Drive the controller through turns in yaw and pitch at a changing speed. Prediction from the
/// way of the head alone.
TEST(BodyModel, PredictsTheJointAnglesOfADrive)
{
  const FrontUnitFollowingController3D controller(controllerParams());
  SimulationState3D state = controller.makeInitialState();
  std::vector<Vec3> head{fromController(state.head_position)};
  std::vector<double> arc{0.0};
  std::vector<std::vector<double>> theta{std::vector<double>(6, 0.0)};
  constexpr double kStep = 0.005;
  double yaw = 0.0;
  double pitch = 0.0;
  for (double t = 0.0; arc.back() < 4.0; t += kStep) {
    asr_sdm_control_msgs::msg::RobotCommand cmd;
    cmd.vel.linear.x = 0.25 + 0.15 * std::sin(1.3 * t);
    cmd.vel.angular.z = cmd.vel.linear.x * 0.9 * std::sin(1.1 * arc.back());
    cmd.vel.angular.y = cmd.vel.linear.x * 0.5 * std::sin(1.7 * arc.back());
    // As asr_sdm_control_manager moves the robot: without roll. The step() of the controller lets
    // the head roll.
    const JointVelocity3D velocity = controller.computeJointVelocity(cmd, state);
    for (std::size_t i = 0; i < state.joints.theta.size(); ++i) {
      state.joints.theta[i] += velocity.theta_dot[i] * kStep;
    }
    const Vec3 position = head.back() + cmd.vel.linear.x * kStep * rotation(yaw, pitch).col(0);
    yaw += cmd.vel.angular.z * kStep;
    pitch += cmd.vel.angular.y * kStep;
    state.head_frame = toController(rotation(yaw, pitch));
    head.push_back(position);
    arc.push_back(arc.back() + (head.back() - head[head.size() - 2]).norm());
    theta.emplace_back(state.joints.theta.begin(), state.joints.theta.end());
  }
  const auto at = [&](double s) {
      const auto it = std::lower_bound(arc.begin(), arc.end(), s);
      return std::min(static_cast<std::size_t>(it - arc.begin()), arc.size() - 1);
    };
  // From 0.6 m on, with the joints bent.
  const std::size_t from = at(0.6);
  std::vector<Vec3> way;
  constexpr double kSpacing = 0.05;
  for (double s = arc[from]; s < 3.9; s += kSpacing) {
    way.push_back(head[at(s)]);
  }
  JointAngles angles;
  for (const double a : theta[from]) {
    angles.push_back(-a);
  }
  const Vec3 axis = (head[from + 1] - head[from]).normalized();
  const PredictedBody body = BodyModel().predict(way, arc[from], kSpacing, axis, angles);
  double largest = 0.0;
  double bent = 0.0;
  for (double s = arc[from]; s < 3.7; s += 0.13) {
    const JointAngles predicted = body.anglesAt(s);
    for (std::size_t i = 0; i < predicted.size(); ++i) {
      largest = std::max(largest, std::abs(predicted[i] + theta[at(s)][i]));
      bent = std::max(bent, std::abs(predicted[i]));
    }
  }
  EXPECT_GT(bent, 0.15);
  EXPECT_LT(largest, 0.02);
}

TEST(PredictedBody, StaysStraightOnAStraightWay)
{
  const PredictedBody body = BodyModel().predict(
    bend(3.0, 1.0, 0.0, 0.0, 0.05), 5.0, 0.05, Vec3::UnitX(), JointAngles(6, 0.0));
  EXPECT_DOUBLE_EQ(body.start(), 5.0);
  EXPECT_NEAR(body.end(), 8.0, 1e-9);
  EXPECT_NEAR(body.length(), 1.183, 1e-9);
  EXPECT_TRUE(body.covers(7.9));
  EXPECT_FALSE(body.covers(8.1));
  EXPECT_FALSE(body.covers(4.9));
  EXPECT_TRUE(body.pointAt(6.02, 0.0).isApprox(Vec3(1.12, 0.0, 0.0), 1e-6));
  EXPECT_TRUE(body.pointAt(6.02, 0.55).isApprox(Vec3(0.57, 0.0, 0.0), 1e-6));
  EXPECT_TRUE(body.pointAt(6.02, 9.0).isApprox(Vec3(1.02 - 1.083, 0.0, 0.0), 1e-6));
}

/// A bent body straightens out once it follows a head that drives straight on.
TEST(PredictedBody, StraightensBehindTheHead)
{
  const PredictedBody body = BodyModel().predict(
    bend(4.0, 1.0, 0.0, 0.0, 0.05), 0.0, 0.05, Vec3::UnitX(), {0.5, 0.2, -0.4, 0.1, 0.3, -0.2});
  EXPECT_GT(std::abs(body.pointAt(0.0, 1.1).y()), 0.05);
  EXPECT_LT(std::abs(body.pointAt(4.0, 1.1).y()), 0.01);
  for (const double a : body.anglesAt(4.0)) {
    EXPECT_NEAR(a, 0.0, 0.02);
  }
}

/// In a tight turn the units leave the track of the head: that is what the prediction is for.
TEST(PredictedBody, LeavesTheTrackInATurnAndReturns)
{
  const std::vector<Vec3> way = bend(1.0, 0.7, M_PI / 2.0, 3.0, 0.05);
  std::vector<Vec3> track{Vec3(-1.5, 0.0, 0.0)};
  track.insert(track.end(), way.begin(), way.end());
  const PredictedBody body =
    BodyModel().predict(way, 0.0, 0.05, Vec3::UnitX(), JointAngles(6, 0.0));
  const auto stray = [&](double s) {
      double most = 0.0;
      for (double b = 0.1; b <= body.length(); b += 0.05) {
        most = std::max(most, distanceTo(track, body.pointAt(s, b)));
      }
      return most;
    };
  EXPECT_LT(stray(0.8), 0.01);
  double most = 0.0;
  for (double s = 1.0; s < 3.5; s += 0.05) {
    most = std::max(most, stray(s));
  }
  EXPECT_GT(most, 0.03);
  EXPECT_LT(most, 0.2);
  EXPECT_LT(stray(body.end() - 0.1), 0.01);
}

TEST(PredictedBody, CornersAndPointsAgree)
{
  const PredictedBody body = BodyModel().predict(
    bend(0.5, 1.0, 1.0, 1.0, 0.05), 0.0, 0.05, Vec3::UnitX(), JointAngles(6, 0.0));
  std::vector<Vec3> corners(body.numCorners());
  for (const double s : {0.0, 0.731, 1.4, body.end()}) {
    body.cornersAt(s, corners.data());
    for (int i = 0; i < body.numCorners(); ++i) {
      EXPECT_TRUE(corners[i].isApprox(body.cornerAt(s, i), 1e-9));
      EXPECT_LT((corners[i] - body.pointAt(s, body.cornerOffsets()[i])).norm(), 1e-9);
    }
  }
}

/// A robot of another length has another number of joints.
TEST(PredictedBody, AnyNumberOfJoints)
{
  BodyModelParams params;
  params.num_joints = 8;
  const BodyModel model(params);
  const PredictedBody body = model.predict(
    bend(0.5, 1.0, 1.5, 4.0, 0.05), 0.0, 0.05, Vec3::UnitX(), JointAngles(16, 0.0));
  EXPECT_NEAR(body.length(), 0.1 + params.rearLength(), 1e-9);
  EXPECT_EQ(body.numCorners(), 18);
  EXPECT_TRUE(body.pointAt(2.0, body.length()).allFinite());
}

TEST(PredictedBody, OnePointAndAWayBackDoNoHarm)
{
  const BodyModel model;
  const PredictedBody one =
    model.predict({Vec3(1.0, 0.0, 0.0)}, 2.0, 0.05, Vec3::Zero(), JointAngles(6, 0.1));
  EXPECT_TRUE(one.pointAt(7.0, 0.5).allFinite());
  EXPECT_DOUBLE_EQ(one.end(), 2.0);
  const PredictedBody back = model.predict(
    {Vec3::Zero(), Vec3(0.05, 0.0, 0.0), Vec3(0.05, 0.0, 0.0), Vec3::Zero()}, 0.0, 0.05,
    Vec3::UnitX(), JointAngles(6, 0.1));
  EXPECT_TRUE(back.pointAt(0.15, 1.0).allFinite());
}

TEST(BodyModel, RejectsBadInput)
{
  BodyModelParams params;
  params.num_joints = 0;
  EXPECT_THROW(BodyModel{params}, std::invalid_argument);
  params = BodyModelParams{};
  params.joint_spacing = 0.01;
  EXPECT_THROW(BodyModel{params}, std::invalid_argument);
  params = BodyModelParams{};
  params.control_link_length = 0.0;
  EXPECT_THROW(BodyModel{params}, std::invalid_argument);
  const BodyModel model;
  EXPECT_THROW(
    model.corners(Vec3::Zero(), Mat3::Identity(), JointAngles(4, 0.0)), std::invalid_argument);
  EXPECT_THROW(
    model.predict({}, 0.0, 0.05, Vec3::UnitX(), JointAngles(6, 0.0)), std::invalid_argument);
}

}  // namespace
}  // namespace amphix::body_model
