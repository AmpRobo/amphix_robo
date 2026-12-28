#include <gtest/gtest.h>

#include <despot/core/globals.h>
#include <despot/core/history.h>
#include <despot/random_streams.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <thread>
#include <vector>

#include "amphix_behavior_planner/intention_belief.hpp"
#include "amphix_behavior_planner/velocity_pomdp.hpp"

namespace avp = amphix::behavior_planner;
using avp::AgentContext;
using avp::IntentionTracker;
using avp::ModelParams;
using avp::PlanningContext;
using avp::Proximity;
using avp::ReferencePath;
using avp::SteeringParams;
using avp::Vec3;
using avp::VelocityPomdp;
using avp::VelocityState;

namespace
{

/// 20 m straight path along +x, robot at `progress` with `speed`.
std::shared_ptr<PlanningContext> straightContext(double progress, double speed)
{
  auto ctx = std::make_shared<PlanningContext>();
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(20, 0, 0)});
  ctx->robot_progress = progress;
  ctx->robot_speed = speed;
  return ctx;
}

/// Agent with its intentions; probability 1 on intention 0.
AgentContext agent(const Vec3 & position, const Vec3 & velocity, std::vector<ReferencePath> paths = {})
{
  AgentContext a;
  a.observation.id = 1;
  a.observation.position = position;
  a.observation.velocity = velocity;
  a.observation.radius = 0.3;
  a.observation.predicted_paths = std::move(paths);
  a.observation.path_confidences.assign(a.observation.predicted_paths.size(), 1.0);
  a.intentions = IntentionTracker::intentionsOf(a.observation);
  a.probabilities.assign(a.intentions.size(), 0.0);
  a.probabilities[0] = 1.0;
  return a;
}

class VelocityPomdpTest : public ::testing::Test
{
protected:
  VelocityPomdpTest() : model(params) {}

  VelocityState start(std::shared_ptr<PlanningContext> ctx, std::vector<int> intentions = {})
  {
    model.setContext(ctx);
    VelocityState state;
    model.initState(state, intentions);
    return state;
  }

  ModelParams params;
  VelocityPomdp model;
};

}  // namespace

TEST_F(VelocityPomdpTest, RobotSpeedFollowsActionAndLimits)
{
  VelocityState s = start(straightContext(0.0, 0.0));
  const double dt = params.step_duration;

  model.stepRobot(s, VelocityPomdp::kAccelerate);
  EXPECT_NEAR(s.speed, params.robot.acceleration * dt, 1e-12);
  EXPECT_NEAR(s.progress, 0.5 * params.robot.acceleration * dt * dt, 1e-12);

  for (int i = 0; i < 20; ++i) {
    model.stepRobot(s, VelocityPomdp::kAccelerate);
  }
  EXPECT_DOUBLE_EQ(s.speed, params.robot.max_speed);

  // Braking to a stop inside one step covers v^2 / 2a.
  s.speed = 0.1;
  const double before = s.progress;
  model.stepRobot(s, VelocityPomdp::kDecelerate);
  EXPECT_DOUBLE_EQ(s.speed, 0.0);
  EXPECT_NEAR(s.progress - before, 0.1 * 0.1 / (2.0 * params.robot.deceleration), 1e-12);
}

TEST_F(VelocityPomdpTest, GoesNoFasterThanTheTrajectory)
{
  // 5 m at 0.2 m/s, then 15 m at 0.5 m/s, which is more than the robot can do.
  auto ctx = straightContext(1.0, 0.2);
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(20, 0, 0)}, {0.0, 25.0, 55.0});
  VelocityState s = start(ctx);
  const double dt = params.step_duration;
  EXPECT_NEAR(model.speedLimit(1.0), 0.2, 1e-12);
  EXPECT_DOUBLE_EQ(model.speedLimit(6.0), params.robot.max_speed);
  EXPECT_NEAR(model.referenceSpeed(1.0), 0.2, 1e-12);
  EXPECT_NEAR(model.speedReward(s), 0.0, 1e-12);  // as fast as it can be here
  model.stepRobot(s, VelocityPomdp::kAccelerate);
  EXPECT_NEAR(s.speed, 0.2, 1e-12);
  EXPECT_NEAR(s.progress, 1.0 + 0.2 * dt, 1e-12);
  model.stepRobot(s, VelocityPomdp::kDecelerate);
  EXPECT_NEAR(s.speed, 0.2 - params.robot.deceleration * dt, 1e-12);
  // Held back, KEEP keeps that speed.
  EXPECT_FALSE(model.followsTrajectory(s));
  model.stepRobot(s, VelocityPomdp::kKeep);
  EXPECT_NEAR(s.speed, 0.2 - params.robot.deceleration * dt, 1e-12);

  // At the speed of the trajectory, KEEP goes along when that gets faster.
  ctx->robot_progress = 5.01;
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(5.05, 0, 0), Vec3(20, 0, 0)}, {0.0, 25.25, 55.0});
  s = start(ctx);
  EXPECT_TRUE(model.followsTrajectory(s));
  model.stepRobot(s, VelocityPomdp::kKeep);
  EXPECT_NEAR(s.speed, 0.2 + params.robot.acceleration * dt, 1e-12);
  // It does not start a stopped robot, and without times it keeps the speed.
  ctx->robot_speed = 0.0;
  s = start(ctx);
  model.stepRobot(s, VelocityPomdp::kKeep);
  EXPECT_DOUBLE_EQ(s.speed, 0.0);
  s = start(straightContext(1.0, 0.38));
  EXPECT_FALSE(model.followsTrajectory(s));
  model.stepRobot(s, VelocityPomdp::kKeep);
  EXPECT_DOUBLE_EQ(s.speed, 0.38);

  // Where the trajectory slows down, so does the robot, whatever the command.
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(20, 0, 0)}, {0.0, 12.5, 87.5});
  ctx->robot_progress = 4.9;
  ctx->robot_speed = 0.4;
  s = start(ctx);
  model.continueCommand(s, 0.4, VelocityPomdp::kCenter, 0.5);
  EXPECT_NEAR(s.speed, 0.2, 1e-9);
}

TEST_F(VelocityPomdpTest, ContinuesACommandAlreadyGiven)
{
  const double a = params.robot.acceleration;
  const double b = params.robot.deceleration;

  // Reaches the target speed part of the way and holds it.
  VelocityState s = start(straightContext(1.0, 0.4));
  model.continueCommand(s, 0.3, VelocityPomdp::kCenter, 0.5);
  const double ramp = 0.1 / b;
  EXPECT_NEAR(s.speed, 0.3, 1e-12);
  EXPECT_NEAR(s.progress, 1.0 + 0.35 * ramp + 0.3 * (0.5 - ramp), 1e-12);

  // Still on the ramp when the time is up.
  s = start(straightContext(1.0, 0.1));
  model.continueCommand(s, 0.4, VelocityPomdp::kCenter, 0.2);
  EXPECT_NEAR(s.speed, 0.1 + 0.2 * a, 1e-12);
  EXPECT_NEAR(s.progress, 1.0 + 0.1 * 0.2 + 0.5 * a * 0.04, 1e-12);

  // Brakes to a stop, never backwards.
  s = start(straightContext(1.0, 0.2));
  model.continueCommand(s, 0.0, VelocityPomdp::kCenter, 5.0);
  EXPECT_DOUBLE_EQ(s.speed, 0.0);
  EXPECT_NEAR(s.progress, 1.0 + 0.2 * 0.2 / (2.0 * b), 1e-12);

  const double progress = s.progress;
  model.continueCommand(s, 0.4, VelocityPomdp::kCenter, 0.0);
  EXPECT_DOUBLE_EQ(s.progress, progress);
  EXPECT_DOUBLE_EQ(s.speed, 0.0);

  // For one step, the same as the action that gave the command.
  VelocityState stepped = start(straightContext(1.0, 0.3));
  VelocityState continued = stepped;
  const int action = VelocityPomdp::encodeAction(VelocityPomdp::kDecelerate, VelocityPomdp::kLeft);
  model.stepRobot(stepped, action);
  model.continueCommand(continued, stepped.speed, VelocityPomdp::kLeft, params.step_duration);
  EXPECT_NEAR(continued.progress, stepped.progress, 1e-9);
  EXPECT_NEAR(continued.speed, stepped.speed, 1e-9);
  EXPECT_NEAR(continued.lateral_offset, stepped.lateral_offset, 1e-9);
  EXPECT_NEAR(continued.yaw_offset, stepped.yaw_offset, 1e-9);
}

TEST_F(VelocityPomdpTest, AgentLeadTimeMovesAgentsUnderTheirIntention)
{
  auto ctx = straightContext(1.0, 0.2);
  // Walks along +x now; the predicted path turns off along +y.
  ctx->agents.push_back(
    agent(Vec3(5, 0, 0), Vec3(0.4, 0, 0), {ReferencePath({Vec3(5, 0, 0), Vec3(5, 9, 0)})}));
  ctx->agent_lead_time = 0.5;

  VelocityState s = start(ctx, {0});  // the path
  EXPECT_NEAR((s.agents[0].position - Vec3(5, 0.2, 0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR(s.agents[0].progress, 0.2, 1e-9);
  s = start(ctx, {1});  // constant velocity
  EXPECT_NEAR((s.agents[0].position - Vec3(5.2, 0, 0)).norm(), 0.0, 1e-9);
  s = start(ctx, {2});  // stop
  EXPECT_NEAR((s.agents[0].position - Vec3(5, 0, 0)).norm(), 0.0, 1e-9);
  // The robot state of the context is already the later one.
  EXPECT_DOUBLE_EQ(s.progress, 1.0);
}

TEST_F(VelocityPomdpTest, ReferenceSpeedBrakesIntoPathEnd)
{
  start(straightContext(0.0, 0.0));
  EXPECT_DOUBLE_EQ(model.referenceSpeed(0.0), params.robot.max_speed);
  EXPECT_DOUBLE_EQ(model.referenceSpeed(20.0), 0.0);
  EXPECT_NEAR(model.referenceSpeed(19.9), std::sqrt(2.0 * params.goal_deceleration * 0.1), 1e-12);

  ModelParams horizon = params;
  horizon.stop_at_path_end = false;
  VelocityPomdp open(horizon);
  open.setContext(straightContext(0.0, 0.0));
  EXPECT_DOUBLE_EQ(open.referenceSpeed(20.0), horizon.robot.max_speed);
}

TEST_F(VelocityPomdpTest, CollisionGeometry)
{
  auto ctx = straightContext(5.0, 0.3);
  // Reach of the body along x from the reference point in the head: nose 0.1, tail 1.1.
  // Contact at 0.1 + 0.3 = 0.4, with the margin of 0.35 at 0.75.
  ctx->agents.push_back(agent(Vec3(5.0, 0.8, 0.0), Vec3::Zero()));   // 0.8 to the side
  ctx->agents.push_back(agent(Vec3(5.0, 0.0, 1.0), Vec3::Zero()));   // 1 m above
  ctx->agents.push_back(agent(Vec3(3.9, 0.6, 0.0), Vec3::Zero()));   // 0.6 beside the tail
  ctx->agents.push_back(agent(Vec3(5.8, 0.0, 0.0), Vec3::Zero()));   // 0.7 from the nose
  ctx->agents.push_back(agent(Vec3(3.6, 0.0, 0.0), Vec3::Zero()));   // 0.3 behind the tail
  VelocityState s = start(ctx, {0, 0, 0, 0, 0});

  EXPECT_NEAR(model.clearance(s, 0), 0.05, 1e-9);
  EXPECT_NEAR(model.clearance(s, 1), 0.25, 1e-9);
  EXPECT_NEAR(model.clearance(s, 2), -0.15, 1e-9);
  EXPECT_NEAR(model.clearance(s, 3), -0.05, 1e-9);
  EXPECT_NEAR(model.clearance(s, 4), -0.45, 1e-9);
  EXPECT_EQ(model.proximity(s, 0), Proximity::kClear);
  EXPECT_EQ(model.proximity(s, 1), Proximity::kClear);
  EXPECT_EQ(model.proximity(s, 2), Proximity::kBeside);
  EXPECT_EQ(model.proximity(s, 3), Proximity::kInFront);
  EXPECT_EQ(model.proximity(s, 4), Proximity::kContact);
  int hit = -1;
  EXPECT_TRUE(model.inCollision(s, &hit));
  EXPECT_EQ(hit, 3);  // not the one beside the tail

  // Ahead of the nose, but far enough to the side to drive past.
  auto passing = straightContext(5.0, 0.3);
  passing->agents.push_back(agent(Vec3(5.4, 0.45, 0.0), Vec3::Zero()));
  s = start(passing, {0});
  EXPECT_EQ(model.proximity(s, 0), Proximity::kBeside);
  EXPECT_FALSE(model.inCollision(s));
}

TEST_F(VelocityPomdpTest, BodyBendsWithThePath)
{
  // 5 m along +x, then along +y. The head is 0.5 m past the corner, the tail 0.6 m before it.
  auto ctx = std::make_shared<PlanningContext>();
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(5, 5, 0)});
  ctx->robot_progress = 5.5;
  ctx->robot_speed = 0.3;
  ctx->agents.push_back(agent(Vec3(4.4, 0.0, 0.0), Vec3::Zero()));   // where the tail is
  ctx->agents.push_back(agent(Vec3(5.0, -0.8, 0.0), Vec3::Zero()));  // straight behind the head
  VelocityState s = start(ctx, {0, 0});
  EXPECT_EQ(model.proximity(s, 0), Proximity::kContact);
  EXPECT_EQ(model.proximity(s, 1), Proximity::kClear);

  // The path has just been replaced by one that starts at the head: the body has not moved.
  auto replaced = std::make_shared<PlanningContext>(*ctx);
  replaced->path = ReferencePath({Vec3(5, 0.5, 0), Vec3(5, 5, 0)});
  replaced->robot_progress = 0.0;
  s = start(replaced, {0, 0});
  EXPECT_NE(model.proximity(s, 0), Proximity::kContact);  // unknown: taken as straight
  EXPECT_EQ(model.proximity(s, 1), Proximity::kContact);
  replaced->path.setHistory({Vec3(5, 0, 0), Vec3(4, 0, 0)});
  s = start(replaced, {0, 0});
  EXPECT_EQ(model.proximity(s, 0), Proximity::kContact);
  EXPECT_EQ(model.proximity(s, 1), Proximity::kClear);
}

/// Speed-only model of a robot as long as the samples of freeDistance() add up to.
ModelParams jointedParams()
{
  ModelParams p;
  p.steering.enabled = false;
  p.body.last_unit += p.robot.rear_length - p.body.rearLength();
  return p;
}

TEST(VelocityPomdpJointed, BodyIsWhereTheJointsPutIt)
{
  const ModelParams params = jointedParams();
  VelocityPomdp model(params);
  auto ctx = straightContext(5.0, 0.3);
  // Both rear joints turned to the left, so that the tail lies to the right of the path.
  const avp::BodyPose bent{Vec3::Zero(), Vec3::UnitX(), {0.0, 0.0, 0.6, 0.0, 0.4, 0.0}};
  ctx->body = avp::predictBody(
    amphix::body_model::BodyModel(params.body), ctx->path, ctx->robot_progress, bent);
  const Vec3 tail = ctx->body->pointAt(5.0, ctx->body->length());
  ASSERT_LT(tail.y(), -0.2);
  ctx->agents = {agent(tail + Vec3(0.0, -0.35, 0.0), Vec3::Zero())};
  VelocityState s;
  model.setContext(ctx);
  model.initState(s, {0});
  EXPECT_TRUE(model.jointed());
  EXPECT_EQ(model.proximity(s, 0), Proximity::kContact);
  EXPECT_NEAR(model.clearance(s, 0), 0.35 - 0.4 - params.collision_margin, 1e-6);

  // Once the robot has driven on, the body has followed the head and lies on the path.
  s.progress = 8.0;
  s.agents[0].position = Vec3(8.0 - 1.0, -0.45, 0.0);
  EXPECT_NEAR(model.clearance(s, 0), 0.05 - params.collision_margin, 0.01);
  // Also where the prediction ends.
  s.progress = ctx->body->end() + 1.0;
  s.agents[0].position = Vec3(s.progress - 1.0, -0.45, 0.0);
  EXPECT_NEAR(model.clearance(s, 0), 0.05 - params.collision_margin, 1e-6);

  // Without the joint angles the tail is taken to lie on the path.
  ctx->body = nullptr;
  model.setContext(ctx);
  model.initState(s, {0});
  EXPECT_FALSE(model.jointed());
  EXPECT_NE(model.proximity(s, 0), Proximity::kContact);

  // Steering leaves the path the shapes were predicted for.
  VelocityPomdp steering{ModelParams{}};
  ctx->body = avp::predictBody(
    amphix::body_model::BodyModel(params.body), ctx->path, ctx->robot_progress, bent);
  steering.setContext(ctx);
  EXPECT_FALSE(steering.jointed());
}

/// A straight body on a straight path is the case both models agree on.
TEST(VelocityPomdpJointed, FreeDistanceAgreesWithTheBodyOnThePath)
{
  const ModelParams params = jointedParams();
  VelocityPomdp on_path(params);
  VelocityPomdp jointed(params);
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto body = avp::predictBody(
    amphix::body_model::BodyModel(params.body), straightContext(5.0, 0.0)->path, 5.0,
    avp::BodyPose{Vec3::Zero(), Vec3::UnitX(), std::vector<double>(6, 0.0)});
  int blocked = 0;
  for (int k = 0; k < 2000; ++k) {
    auto ctx = straightContext(5.0, 0.4 * unit(rng));
    const double heading = 2.0 * M_PI * unit(rng);
    ctx->agents = {agent(
        Vec3(3.0 + 6.0 * unit(rng), 4.0 * unit(rng) - 2.0, 0.0),
        0.5 * unit(rng) * Vec3(std::cos(heading), std::sin(heading), 0.0))};
    VelocityState s;
    on_path.setContext(ctx);
    on_path.initState(s, {0});
    auto known = std::make_shared<PlanningContext>(*ctx);
    known->body = body;
    jointed.setContext(known);
    for (const bool yield : {false, true}) {
      const double expected = on_path.freeDistance(s, 4.0, yield);
      const double free = jointed.freeDistance(s, 4.0, yield);
      blocked += std::isfinite(expected);
      if (std::isfinite(expected) || std::isfinite(free)) {
        EXPECT_NEAR(free, expected, 1e-6) << "case " << k << " yield " << yield;
      }
    }
  }
  EXPECT_GT(blocked, 300);
}

/// Around a tight turn, where the tail swings out: when nothing has to be waited for, driving on
/// touches nobody.
TEST(VelocityPomdpJointed, NobodyIsTouchedWhereTheWayIsFree)
{
  const ModelParams params = jointedParams();
  VelocityPomdp model(params);
  std::vector<Vec3> points;
  for (double x = 0.0; x < 5.0; x += 0.1) {
    points.emplace_back(x, 0.0, 0.0);
  }
  for (double a = 0.0; a < M_PI / 2.0; a += 0.1 / 0.7) {
    points.emplace_back(5.0 + 0.7 * std::sin(a), 0.7 - 0.7 * std::cos(a), 0.0);
  }
  for (double y = 0.7; y < 12.0; y += 0.1) {
    points.emplace_back(5.7, y, 0.0);
  }
  auto ctx = std::make_shared<PlanningContext>();
  ctx->path = ReferencePath(points);
  ctx->robot_progress = 4.0;
  ctx->robot_speed = 0.4;
  ctx->body = avp::predictBody(
    amphix::body_model::BodyModel(params.body), ctx->path, 4.0,
    avp::BodyPose{Vec3::Zero(), Vec3::UnitX(), std::vector<double>(6, 0.0)});
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  int free = 0;
  int contacts_of_blocked = 0;
  for (int k = 0; k < 3000; ++k) {
    const double heading = 2.0 * M_PI * unit(rng);
    ctx->agents = {agent(
        Vec3(3.0 + 5.0 * unit(rng), 5.0 * unit(rng) - 1.5, 0.0),
        0.4 * unit(rng) * Vec3(std::cos(heading), std::sin(heading), 0.0))};
    VelocityState s;
    model.setContext(ctx);
    model.initState(s, {0});
    if (model.proximity(s, 0) == Proximity::kContact) {
      continue;
    }
    const bool is_free = std::isinf(model.freeDistance(s, 6.0));
    // Who runs into the body where the nose has been already does so whatever the robot does.
    const double nose = ctx->robot_progress + params.robot.front_length;
    double gap = std::numeric_limits<double>::infinity();
    constexpr double kStep = 0.1;  // [s]
    for (double t = 0.0; t < 12.0; t += kStep) {
      const double ahead = s.progress + params.robot.front_length - nose;
      for (double b = 0.0; b <= std::min(ahead, ctx->body->length()); b += 0.02) {
        const Vec3 point = ctx->body->pointAt(s.progress, b);
        gap = std::min(
          gap, (point - s.agents[0].position).norm() - params.robot.radius - s.agents[0].radius);
      }
      s.progress += 0.4 * kStep;
      s.agents[0].position += kStep * s.agents[0].velocity;
    }
    free += is_free;
    if (is_free) {
      EXPECT_GT(gap, 0.0) << "case " << k;
    } else {
      contacts_of_blocked += gap < 0.0;
    }
  }
  EXPECT_GT(free, 500);
  EXPECT_GT(contacts_of_blocked, 100);
}

TEST_F(VelocityPomdpTest, StepIntoAgentIsTerminalCrash)
{
  auto ctx = straightContext(5.0, 0.4);
  ctx->agents.push_back(agent(Vec3(5.9, 0.0, 0.0), Vec3::Zero()));  // clearance 0.05
  VelocityState s = start(ctx, {1});  // constant velocity, standing still
  double reward = 0.0;
  despot::OBS_TYPE obs = 0;
  EXPECT_TRUE(model.Step(s, 0.5, VelocityPomdp::kKeep, reward, obs));
  EXPECT_LT(reward, model.crashPenalty(0.4) + 1e-9);
}

TEST_F(VelocityPomdpTest, StoppedRobotIsHitToo)
{
  // Close to a stopped robot, in front of it or beside the tail: no crash.
  auto ctx = straightContext(5.0, 0.0);
  ctx->agents.push_back(agent(Vec3(5.6, 0.0, 0.0), Vec3::Zero()));
  ctx->agents.push_back(agent(Vec3(4.0, 0.5, 0.0), Vec3::Zero()));
  VelocityState s = start(ctx, {1, 1});
  double reward = 0.0;
  despot::OBS_TYPE obs = 0;
  EXPECT_FALSE(model.Step(s, 0.5, VelocityPomdp::kKeep, reward, obs));
  EXPECT_GT(reward, -1.0 - 2.0 * params.proximity_penalty);

  // Walking into its body is a crash all the same, a milder one than at speed.
  bool crash = false;
  ctx->agents = {agent(Vec3(4.0, 0.39, 0.0), Vec3(0.0, -0.3, 0.0))};
  s = start(ctx, {0});
  EXPECT_DOUBLE_EQ(model.agentReward(s, 0.0, crash), model.crashPenalty(0.0));
  EXPECT_TRUE(crash);
  EXPECT_LT(model.agentReward(s, 0.4, crash), model.crashPenalty(0.0));
  EXPECT_TRUE(crash);
  EXPECT_TRUE(model.Step(s, 0.5, VelocityPomdp::kKeep, reward, obs));
  EXPECT_LT(reward, -100.0);
}

TEST_F(VelocityPomdpTest, BeingCloseToAnAgentCostsLittle)
{
  // The head is past the agent, which is beside the tail in half the margin.
  auto ctx = straightContext(5.0, 0.4);
  ctx->agents.push_back(
    agent(Vec3(4.0, 0.4 + 0.5 * params.collision_margin, 0.0), Vec3::Zero()));
  VelocityState s = start(ctx, {1});
  bool crash = true;
  EXPECT_NEAR(model.agentReward(s, 0.4, crash), -0.5 * params.proximity_penalty, 1e-9);
  EXPECT_FALSE(crash);

  // Outside of the margin nothing.
  ctx->agents = {agent(Vec3(4.0, 0.8, 0.0), Vec3::Zero())};
  EXPECT_DOUBLE_EQ(model.agentReward(start(ctx, {1}), 0.4, crash), 0.0);
  // In front at that distance the same for a stopped robot, so that it waits further away, and a
  // crash for one that drives on.
  ctx->agents = {agent(Vec3(5.1 + 0.4 + 0.5 * params.collision_margin, 0.0, 0.0), Vec3::Zero())};
  s = start(ctx, {1});
  EXPECT_NEAR(model.agentReward(s, 0.0, crash), -0.5 * params.proximity_penalty, 1e-9);
  EXPECT_FALSE(crash);
  EXPECT_LT(model.agentReward(s, 0.4, crash), -100.0);
  EXPECT_TRUE(crash);
}

TEST_F(VelocityPomdpTest, FreeDistanceCountsTheWholeBody)
{
  constexpr double kSpacing = 0.15;  // resolution of the search along the path
  const auto free = [&](std::shared_ptr<PlanningContext> ctx) {
      return model.freeDistance(start(ctx, std::vector<int>(ctx->agents.size(), 0)), 4.0);
    };
  EXPECT_TRUE(std::isinf(free(straightContext(5.0, 0.4))));

  // Standing 2 m in front of the nose: up to its zone, not beyond.
  auto ctx = straightContext(5.0, 0.4);
  ctx->agents = {agent(Vec3(7.1, 0.0, 0.0), Vec3::Zero())};
  EXPECT_LE(free(ctx), 2.0 - 0.75 + 1e-9);
  EXPECT_GT(free(ctx), 2.0 - 0.75 - 2.0 * kSpacing);
  // Beside the path.
  ctx->agents = {agent(Vec3(7.1, 0.8, 0.0), Vec3::Zero())};
  EXPECT_TRUE(std::isinf(free(ctx)));

  // Crossing 2 m in front of the nose, which is there in 5 s, the tail 3 s later. `delay` is
  // when the agent is on the path.
  const auto crossing = [&](double delay) {
      ctx->agents = {agent(Vec3(7.1, -0.5 * delay, 0.0), Vec3(0.0, 0.5, 0.0))};
      return free(ctx);
    };
  EXPECT_TRUE(std::isinf(crossing(1.0)));    // gone before the nose gets there
  EXPECT_TRUE(std::isinf(crossing(12.0)));   // comes when the tail has left
  EXPECT_LT(crossing(5.0), 2.0);             // meets the head
  EXPECT_LT(crossing(8.0), 2.0);             // the head is past it, the body is not
  ModelParams head_only = params;
  head_only.robot.rear_length = 0.0;
  VelocityPomdp head(head_only);
  crossing(8.0);
  head.setContext(ctx);
  VelocityState s;
  head.initState(s, {0});
  EXPECT_TRUE(std::isinf(head.freeDistance(s, 4.0)));

  // On a trajectory that gets slower on the way, the tail leaves later than at full speed.
  EXPECT_TRUE(std::isinf(crossing(12.0)));
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(6, 0, 0), Vec3(20, 0, 0)}, {0.0, 15.0, 85.0});
  EXPECT_LT(free(ctx), 2.0);
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(20, 0, 0)});

  // Yielding, the robot also waits for the one it would be faster than, but not for one that has
  // crossed already.
  crossing(12.0);
  EXPECT_LT(model.freeDistance(start(ctx, {0}), 4.0, true), 2.0);
  crossing(-2.0);
  EXPECT_TRUE(std::isinf(model.freeDistance(start(ctx, {0}), 4.0, true)));

  // The nose is through already and the agent heads for the body. It would get there with the
  // robot stopped, not with the robot driving on.
  ctx->agents = {agent(Vec3(4.5, -1.6, 0.0), Vec3(0.0, 0.4, 0.0))};
  EXPECT_TRUE(std::isinf(free(ctx)));
  // One it can still stop for, further on, is not forgotten over that.
  ctx->agents.push_back(agent(Vec3(6.6, 0.0, 0.0), Vec3::Zero()));
  EXPECT_LT(free(ctx), 1.0);

  // Stopped with the nose at the edge of its way, close but not to be hit: wait there.
  ctx = straightContext(5.0, 0.0);
  ctx->agents = {agent(Vec3(5.6, -1.0, 0.0), Vec3(0.0, 0.3, 0.0))};
  EXPECT_DOUBLE_EQ(free(ctx), 0.0);
}

TEST_F(VelocityPomdpTest, FreeRoadRewardAndGoal)
{
  VelocityState s = start(straightContext(5.0, params.robot.max_speed));
  double reward = 1.0;
  despot::OBS_TYPE obs = 0;
  EXPECT_FALSE(model.Step(s, 0.3, VelocityPomdp::kKeep, reward, obs));
  EXPECT_DOUBLE_EQ(reward, 0.0);

  // Stopped at the end of the path: goal.
  VelocityState g = start(straightContext(19.9, 0.0));
  EXPECT_TRUE(model.reachedGoal(g));

  // Driving past the end is a crash.
  VelocityState over = start(straightContext(20.15, 0.4));
  EXPECT_TRUE(model.Step(over, 0.3, VelocityPomdp::kKeep, reward, obs));
  EXPECT_LT(reward, -100.0);
}

TEST_F(VelocityPomdpTest, NoiseOfOneStepIsNotWhatAnAgentGoesOnWith)
{
  auto ctx = straightContext(1.0, 0.0);
  ctx->agents.push_back(
    agent(Vec3(5, 3, 0), Vec3(0.1, 0, 0), {ReferencePath({Vec3(5, 3, 0), Vec3(9, 3, 0)})}));
  for (const int intention : {0, 1}) {  // along the path, constant velocity
    VelocityState s = start(ctx, {intention});
    model.stepAgent(s.agents[0], 2.0, 0.0);
    EXPECT_GT(s.agents[0].position.x(), 5.1);
    EXPECT_NEAR((s.agents[0].velocity - Vec3(0.1, 0, 0)).norm(), 0.0, 1e-9);
  }
}

TEST_F(VelocityPomdpTest, AgentIntentions)
{
  auto ctx = straightContext(0.0, 0.0);
  const ReferencePath north({Vec3(10, -3, 0), Vec3(10, 3, 0)});
  ctx->agents.push_back(agent(Vec3(10, -2, 0), Vec3(0.0, 0.6, 0.0), {north}));
  VelocityState s = start(ctx, {0});
  const double dt = params.step_duration;

  // Path intention: along the path at the observed speed.
  VelocityState on_path = s;
  model.stepAgent(on_path.agents[0], 0.0, 0.0);
  EXPECT_NEAR((on_path.agents[0].position - Vec3(10, -2 + 0.6 * dt, 0)).norm(), 0.0, 1e-9);

  // Constant velocity.
  VelocityState cv = start(ctx, {1});
  model.stepAgent(cv.agents[0], 0.0, 0.0);
  EXPECT_NEAR((cv.agents[0].position - Vec3(10, -2 + 0.6 * dt, 0)).norm(), 0.0, 1e-9);

  // Stop.
  VelocityState stop = start(ctx, {2});
  model.stepAgent(stop.agents[0], 1.0, 1.0);
  EXPECT_NEAR((stop.agents[0].position - Vec3(10, -2, 0)).norm(), 0.0, 1e-12);
}

TEST_F(VelocityPomdpTest, StepIsDeterministicPerRandomNumber)
{
  auto ctx = straightContext(0.0, 0.2);
  ctx->agents.push_back(agent(Vec3(5, 1, 0), Vec3(0.3, 0.0, 0.0)));
  VelocityState a = start(ctx, {0});
  VelocityState b = a;
  VelocityState c = a;
  double r = 0.0;
  despot::OBS_TYPE oa = 0, ob = 0, oc = 0;
  model.Step(a, 0.25, VelocityPomdp::kKeep, r, oa);
  model.Step(b, 0.25, VelocityPomdp::kKeep, r, ob);
  model.Step(c, 0.75, VelocityPomdp::kKeep, r, oc);
  EXPECT_EQ(oa, ob);
  EXPECT_EQ(a.agents[0].position, b.agents[0].position);
  EXPECT_NE(a.agents[0].position, c.agents[0].position);
  EXPECT_DOUBLE_EQ(model.ObsProb(oa, a, VelocityPomdp::kKeep), 1.0);
  EXPECT_DOUBLE_EQ(model.ObsProb(oa + 1, a, VelocityPomdp::kKeep), 0.0);
}

TEST_F(VelocityPomdpTest, RolloutPolicy)
{
  // Free road, slow: speed up.
  EXPECT_EQ(model.rolloutAction(start(straightContext(0.0, 0.0))), VelocityPomdp::kAccelerate);
  // At the reference speed: keep.
  EXPECT_EQ(
    model.rolloutAction(start(straightContext(0.0, params.robot.max_speed))),
    VelocityPomdp::kKeep);

  // Agent standing in the corridor just ahead: brake. Going straight, the rollout does not
  // start a swerve of its own.
  auto ctx = straightContext(0.0, 0.4);
  ctx->agents.push_back(agent(Vec3(1.5, 0.2, 0.0), Vec3::Zero()));
  EXPECT_EQ(model.rolloutAction(start(ctx, {1})), VelocityPomdp::kDecelerate);

  // Crosses 0.8 m in front of the nose while the body would be there: wait for it, although the
  // head would be past in time. Speed up again once it is through.
  auto crossing = straightContext(5.0, 0.4);
  crossing->agents.push_back(agent(Vec3(6.7, -2.0, 0.0), Vec3(0.0, 0.5, 0.0)));
  crossing->robot_progress = 5.8;
  EXPECT_EQ(model.rolloutAction(start(crossing, {0})), VelocityPomdp::kDecelerate);
  crossing->robot_speed = 0.0;
  EXPECT_EQ(model.rolloutAction(start(crossing, {0})), VelocityPomdp::kKeep);
  crossing->agents = {agent(Vec3(6.7, 0.8, 0.0), Vec3(0.0, 0.5, 0.0))};
  EXPECT_EQ(model.rolloutAction(start(crossing, {0})), VelocityPomdp::kAccelerate);
  // The head is past its way and the body in it: out of there, no braking.
  auto through = straightContext(5.0, 0.4);
  through->agents.push_back(agent(Vec3(4.5, -1.6, 0.0), Vec3(0.0, 0.4, 0.0)));
  EXPECT_EQ(model.rolloutAction(start(through, {0})), VelocityPomdp::kKeep);

  // Same agent well to the side: ignored.
  auto side = straightContext(0.0, 0.0);
  side->agents.push_back(agent(Vec3(1.5, 3.0, 0.0), Vec3::Zero()));
  EXPECT_EQ(model.rolloutAction(start(side, {1})), VelocityPomdp::kAccelerate);

  // Without steering only the speed rule is left.
  ModelParams speed_only = params;
  speed_only.steering.enabled = false;
  VelocityPomdp plain(speed_only);
  plain.setContext(ctx);
  VelocityState s;
  plain.initState(s, {1});
  EXPECT_EQ(plain.rolloutAction(s), VelocityPomdp::kDecelerate);
}

TEST_F(VelocityPomdpTest, RolloutSteering)
{
  const auto rollout = [this](std::shared_ptr<PlanningContext> ctx, std::vector<int> i = {}) {
      return model.rolloutAction(start(ctx, i));
    };
  const auto steeringOf = [&](std::shared_ptr<PlanningContext> ctx, std::vector<int> i = {}) {
      return VelocityPomdp::steeringOf(rollout(ctx, i));
    };

  // A swerve the search has started is kept, toward whichever side it turns.
  auto ahead = straightContext(0.0, 0.4);
  ahead->agents.push_back(agent(Vec3(2.5, 0.0, 0.0), Vec3::Zero()));
  EXPECT_EQ(steeringOf(ahead, {1}), VelocityPomdp::kCenter);  // not started: back to the path
  ahead->robot_yaw_offset = 0.1;
  EXPECT_EQ(steeringOf(ahead, {1}), VelocityPomdp::kLeft);
  ahead->robot_yaw_offset = -0.1;
  EXPECT_EQ(steeringOf(ahead, {1}), VelocityPomdp::kRight);
  // Over an agent on the path the corridor (0.5 m) is too low: given up, back to the path.
  ahead->robot_yaw_offset = 0.0;
  ahead->robot_pitch_offset = 0.1;
  EXPECT_EQ(steeringOf(ahead, {1}), VelocityPomdp::kDown);
  // Over one below the path it is not.
  auto low = straightContext(0.0, 0.4);
  low->agents.push_back(agent(Vec3(2.5, 0.0, -0.3), Vec3::Zero()));
  low->robot_pitch_offset = 0.1;
  EXPECT_EQ(steeringOf(low, {1}), VelocityPomdp::kUp);

  // Agent below and to the right, robot turning up and to the left: keeps turning that way.
  auto below = straightContext(0.0, 0.4);
  below->agents.push_back(agent(Vec3(2.5, -0.2, -0.2), Vec3::Zero()));
  below->robot_yaw_offset = 0.2;
  below->robot_pitch_offset = 0.1;
  EXPECT_EQ(steeringOf(below, {1}), VelocityPomdp::kUpLeft);

  // Turning toward a side the corridor has no room on: given up, back toward the path.
  auto no_room = straightContext(0.0, 0.4);
  no_room->robot_lateral_offset = 0.5;
  no_room->robot_yaw_offset = 0.1;
  no_room->agents.push_back(agent(Vec3(2.5, 0.6, 0.0), Vec3::Zero()));
  EXPECT_EQ(VelocityPomdp::yawDirection(steeringOf(no_room, {1})), -1);

  // Already beside the agent: straighten out along the path, do not turn back into it yet.
  auto beside = straightContext(0.0, 0.4);
  beside->robot_lateral_offset = 0.8;
  beside->robot_yaw_offset = 0.3;
  beside->agents.push_back(agent(Vec3(1.5, 0.0, 0.0), Vec3::Zero()));
  EXPECT_EQ(steeringOf(beside, {1}), VelocityPomdp::kRight);
  beside->robot_yaw_offset = 0.0;
  EXPECT_EQ(steeringOf(beside, {1}), VelocityPomdp::kCenter);

  // A swerve that clears the agent by the time the robot gets there does not brake: the robot
  // needs its speed to turn. The same robot going straight brakes.
  auto clearing = straightContext(0.0, 0.4);
  clearing->robot_lateral_offset = 0.6;
  clearing->robot_yaw_offset = 0.4;
  clearing->agents.push_back(agent(Vec3(1.5, 0.0, 0.0), Vec3::Zero()));
  EXPECT_EQ(VelocityPomdp::speedOf(rollout(clearing, {1})), VelocityPomdp::kKeep);
  clearing->robot_yaw_offset = 0.0;
  EXPECT_EQ(VelocityPomdp::speedOf(rollout(clearing, {1})), VelocityPomdp::kDecelerate);

  // Free road, left of and above the path: back down and to the right.
  auto off = straightContext(0.0, 0.4);
  off->robot_lateral_offset = 0.5;
  off->robot_vertical_offset = 0.3;
  EXPECT_EQ(steeringOf(off), VelocityPomdp::kDownRight);

  // Already turning back fast enough: hold the heading.
  off->robot_vertical_offset = 0.0;
  off->robot_yaw_offset = std::atan(-0.5 / params.steering.policy_return_distance);
  EXPECT_EQ(steeringOf(off), VelocityPomdp::kCenter);

  // Stopped: turning does nothing, so it does not try.
  auto stopped = straightContext(0.0, 0.0);
  stopped->robot_lateral_offset = 0.5;
  EXPECT_EQ(steeringOf(stopped), VelocityPomdp::kCenter);
}

TEST(VelocityPomdpActions, NineSteeringsTimesThreeSpeeds)
{
  ModelParams params;
  VelocityPomdp model(params);
  EXPECT_EQ(model.NumActions(), 27);
  params.steering.enabled = false;
  EXPECT_EQ(VelocityPomdp(params).NumActions(), 3);

  // The speed actions alone are the straight-ahead actions.
  for (int speed = 0; speed < VelocityPomdp::kNumSpeedActions; ++speed) {
    EXPECT_EQ(VelocityPomdp::encodeAction(speed, VelocityPomdp::kCenter), speed);
  }
  for (int a = 0; a < model.NumActions(); ++a) {
    const int speed = VelocityPomdp::speedOf(a);
    const int steering = VelocityPomdp::steeringOf(a);
    EXPECT_EQ(VelocityPomdp::encodeAction(speed, steering), a);
    EXPECT_EQ(
      VelocityPomdp::steeringFor(
        VelocityPomdp::yawDirection(steering), VelocityPomdp::pitchDirection(steering)),
      steering);
  }

  // 3 x 3 grid: rows up / level / down, columns left / straight / right.
  const int grid[3][3] = {
    {VelocityPomdp::kUpLeft, VelocityPomdp::kUp, VelocityPomdp::kUpRight},
    {VelocityPomdp::kLeft, VelocityPomdp::kCenter, VelocityPomdp::kRight},
    {VelocityPomdp::kDownLeft, VelocityPomdp::kDown, VelocityPomdp::kDownRight},
  };
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      EXPECT_EQ(VelocityPomdp::pitchDirection(grid[row][col]), 1 - row);
      EXPECT_EQ(VelocityPomdp::yawDirection(grid[row][col]), 1 - col);
    }
  }
  EXPECT_STREQ(VelocityPomdp::steeringName(VelocityPomdp::kDownLeft), "DOWN_LEFT");
  EXPECT_STREQ(
    VelocityPomdp::actionName(
      VelocityPomdp::encodeAction(VelocityPomdp::kDecelerate, VelocityPomdp::kUp)),
    "DECELERATE");
}

TEST_F(VelocityPomdpTest, SteeringTurnsTheHeadingAndMovesAlongIt)
{
  const double dt = params.step_duration;
  const double v = 0.4;
  const double rate = params.steering.max_yaw_rate;  // 0.2 rad/s < max_curvature * v
  VelocityState s = start(straightContext(5.0, v));

  model.stepRobot(s, VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kLeft));
  EXPECT_NEAR(s.yaw_offset, rate * dt, 1e-12);
  EXPECT_DOUBLE_EQ(s.pitch_offset, 0.0);
  // Moved along the mean heading of the step.
  EXPECT_NEAR(s.lateral_offset, v * dt * std::sin(0.5 * rate * dt), 1e-12);
  EXPECT_NEAR(s.progress, 5.0 + v * dt * std::cos(0.5 * rate * dt), 1e-12);
  EXPECT_DOUBLE_EQ(s.vertical_offset, 0.0);
  EXPECT_NEAR(model.robotPosition(s).y(), s.lateral_offset, 1e-12);

  // UP_RIGHT turns both axes; CENTER keeps the heading offset and keeps drifting left.
  model.stepRobot(s, VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kUpRight));
  EXPECT_NEAR(s.yaw_offset, 0.0, 1e-12);
  EXPECT_NEAR(s.pitch_offset, params.steering.max_pitch_rate * dt, 1e-12);
  EXPECT_GT(s.vertical_offset, 0.0);
  const double lateral = s.lateral_offset;
  const double pitch = s.pitch_offset;
  model.stepRobot(s, VelocityPomdp::kKeep);
  EXPECT_DOUBLE_EQ(s.pitch_offset, pitch);
  EXPECT_DOUBLE_EQ(s.lateral_offset, lateral);  // yaw offset back to zero
  const Vec3 heading = model.robotHeading(s);
  EXPECT_NEAR(heading.norm(), 1.0, 1e-12);
  EXPECT_NEAR(heading.z(), std::sin(pitch), 1e-12);
}

TEST_F(VelocityPomdpTest, TurnRateNeedsSpeed)
{
  const double dt = params.step_duration;
  const int left = VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kLeft);

  // Stopped: cannot turn.
  VelocityState stopped = start(straightContext(5.0, 0.0));
  model.stepRobot(stopped, left);
  EXPECT_DOUBLE_EQ(stopped.yaw_offset, 0.0);
  EXPECT_DOUBLE_EQ(stopped.lateral_offset, 0.0);

  // Slow: the curvature limit, not the rate limit.
  const double v = 0.1;
  ASSERT_LT(params.steering.max_curvature * v, params.steering.max_yaw_rate);
  VelocityState slow = start(straightContext(5.0, v));
  model.stepRobot(slow, left);
  EXPECT_NEAR(slow.yaw_offset, params.steering.max_curvature * v * dt, 1e-12);
}

TEST_F(VelocityPomdpTest, CorridorAndHeadingLimits)
{
  const SteeringParams & sp = params.steering;
  VelocityState s = start(straightContext(0.0, 0.4));
  const int left = VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kLeft);
  double max_yaw = 0.0;
  for (int i = 0; i < 60; ++i) {
    model.stepRobot(s, left);
    max_yaw = std::max(max_yaw, s.yaw_offset);
    ASSERT_LE(s.lateral_offset, sp.max_lateral_offset + 1e-12);
  }
  EXPECT_DOUBLE_EQ(max_yaw, sp.max_yaw_offset);
  // Held at the edge of the corridor, heading along the path.
  EXPECT_DOUBLE_EQ(s.lateral_offset, sp.max_lateral_offset);
  EXPECT_LT(s.yaw_offset, sp.max_yaw_offset);

  // A corridor of zero height disables up and down.
  ModelParams flat = params;
  flat.steering.max_vertical_offset = 0.0;
  VelocityPomdp level(flat);
  level.setContext(straightContext(0.0, 0.4));
  VelocityState l;
  level.initState(l, {});
  level.stepRobot(l, VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kUpLeft));
  EXPECT_DOUBLE_EQ(l.pitch_offset, 0.0);
  EXPECT_DOUBLE_EQ(l.vertical_offset, 0.0);
  EXPECT_GT(l.yaw_offset, 0.0);
}

TEST_F(VelocityPomdpTest, OffsetShiftsTheBody)
{
  auto ctx = straightContext(5.0, 0.3);
  ctx->agents.push_back(agent(Vec3(5.0, 0.0, 0.0), Vec3::Zero()));
  ctx->robot_lateral_offset = 0.8;  // collision distance 0.75
  VelocityState s = start(ctx, {0});
  EXPECT_NEAR(model.clearance(s, 0), 0.05, 1e-9);
  EXPECT_FALSE(model.inCollision(s));

  // Heading to the right, toward the agent: the front swings closer.
  ctx->robot_yaw_offset = -0.5;
  VelocityState turned = start(ctx, {0});
  EXPECT_LT(model.clearance(turned, 0), 0.05);

  // The context offsets are ignored without steering.
  ModelParams speed_only = params;
  speed_only.steering.enabled = false;
  VelocityPomdp plain(speed_only);
  plain.setContext(ctx);
  VelocityState p;
  plain.initState(p, {0});
  EXPECT_DOUBLE_EQ(p.lateral_offset, 0.0);
  EXPECT_DOUBLE_EQ(p.yaw_offset, 0.0);
  EXPECT_TRUE(plain.inCollision(p));
}

TEST_F(VelocityPomdpTest, OffsetAndSteeringCosts)
{
  auto ctx = straightContext(5.0, params.robot.max_speed);
  ctx->robot_lateral_offset = 0.5;
  ctx->robot_vertical_offset = -0.25;
  VelocityState s = start(ctx);
  const SteeringParams & sp = params.steering;
  EXPECT_NEAR(
    model.offsetReward(s),
    -sp.lateral_offset_penalty * 0.5 / sp.max_lateral_offset -
    sp.vertical_offset_penalty * 0.25 / sp.max_vertical_offset, 1e-12);

  EXPECT_DOUBLE_EQ(model.actionPenalty(VelocityPomdp::kKeep), 0.0);
  EXPECT_DOUBLE_EQ(
    model.actionPenalty(VelocityPomdp::encodeAction(VelocityPomdp::kKeep, VelocityPomdp::kLeft)),
    -sp.steering_penalty);
  EXPECT_DOUBLE_EQ(
    model.actionPenalty(
      VelocityPomdp::encodeAction(VelocityPomdp::kDecelerate, VelocityPomdp::kDownRight)),
    -params.decel_penalty - 2.0 * sp.steering_penalty);

  // Step charges the offset at the start of the step.
  VelocityState t = s;
  double reward = 0.0;
  despot::OBS_TYPE obs = 0;
  model.Step(t, 0.3, VelocityPomdp::kKeep, reward, obs);
  EXPECT_NEAR(reward, model.offsetReward(s), 1e-12);

  // The robot's offset is part of the observation.
  VelocityState on_path = start(straightContext(5.0, params.robot.max_speed));
  EXPECT_NE(model.observe(s), model.observe(on_path));
}

TEST_F(VelocityPomdpTest, Bounds)
{
  despot::Globals::config.discount = 0.95;
  despot::Globals::config.max_policy_sim_len = 20;

  std::unique_ptr<despot::ParticleUpperBound> upper(model.CreateParticleUpperBound("DEFAULT"));
  std::unique_ptr<despot::ParticleLowerBound> lower(model.CreateParticleLowerBound("DEFAULT"));

  // Free road at the reference speed: nothing to lose.
  VelocityState cruising = start(straightContext(0.0, params.robot.max_speed));
  EXPECT_NEAR(upper->Value(cruising), 0.0, 1e-12);

  // Agent close ahead: braking does not avoid it, the lower bound is the crash.
  auto ctx = straightContext(0.0, 0.4);
  ctx->agents.push_back(agent(Vec3(0.9, 0.0, 0.0), Vec3(-0.5, 0.0, 0.0)));
  VelocityState blocked = start(ctx, {1});
  const auto lowerValue = [&](VelocityState state) {
      state.weight = 1.0;
      std::vector<despot::State *> particles{&state};
      return lower->Value(particles);
    };
  const despot::ValuedAction lb = lowerValue(blocked);
  EXPECT_EQ(lb.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(lb.value, -100.0);
  EXPECT_LE(lb.value, upper->Value(blocked));

  // Coming for the body behind the head: stopping would let it, so the bound drives on.
  auto through = straightContext(5.0, 0.4);
  through->agents.push_back(agent(Vec3(4.5, -1.6, 0.0), Vec3(0.0, 0.4, 0.0)));
  const despot::ValuedAction through_lb = lowerValue(start(through, {0}));
  EXPECT_EQ(through_lb.action, VelocityPomdp::kKeep);
  EXPECT_GT(through_lb.value, -50.0);

  // On a slow trajectory the body lies in the way of an agent for long. The head is through, and
  // the agent gets there in 10 s, before the tail has left: neither driving on nor stopping helps.
  auto slow = straightContext(5.4, 0.1);
  slow->path = ReferencePath({Vec3(0, 0, 0), Vec3(20, 0, 0)}, {0.0, 200.0});
  slow->agents.push_back(agent(Vec3(5.0, -4.0, 0.0), Vec3(0.0, 0.4, 0.0)));
  EXPECT_LT(lowerValue(start(slow, {0})).value, -50.0);

  // Nothing to brake for: cruise on (open path end, so the end is no threat either).
  ModelParams horizon = params;
  horizon.stop_at_path_end = false;
  VelocityPomdp open(horizon);
  std::unique_ptr<despot::ParticleLowerBound> open_lower(open.CreateParticleLowerBound("DEFAULT"));
  auto free_ctx = straightContext(0.0, params.robot.max_speed);
  free_ctx->agents.push_back(agent(Vec3(3.0, 1.5, 0.0), Vec3::Zero()));  // beside, standing
  open.setContext(free_ctx);
  VelocityState cruising_open;
  open.initState(cruising_open, {1});
  cruising_open.weight = 1.0;
  std::vector<despot::State *> open_particles{&cruising_open};
  const despot::ValuedAction free_lb = open_lower->Value(open_particles);
  EXPECT_EQ(free_lb.action, VelocityPomdp::kKeep);
  EXPECT_NEAR(free_lb.value, 0.0, 1e-12);

  // Standing agent in the way, well ahead: cruise, then brake to a stop in front of it.
  // Better than stopping now, worse than the free road.
  auto far_ctx = straightContext(0.0, params.robot.max_speed);
  far_ctx->agents.push_back(agent(Vec3(5.0, 0.0, 0.0), Vec3::Zero()));
  const despot::ValuedAction far_lb = lowerValue(start(far_ctx, {1}));
  EXPECT_EQ(far_lb.action, VelocityPomdp::kKeep);
  EXPECT_LT(far_lb.value, 0.0);
  EXPECT_GT(far_lb.value, -params.speed_reward_factor / (1.0 - 0.95));

  // Off the path while cruising: the offset is paid on the way.
  auto off_ctx = straightContext(0.0, params.robot.max_speed);
  off_ctx->robot_lateral_offset = 0.5;
  open.setContext(off_ctx);
  VelocityState off;
  open.initState(off, {});
  off.weight = 1.0;
  std::vector<despot::State *> off_particles{&off};
  EXPECT_NEAR(open_lower->Value(off_particles).value, open.offsetReward(off) / (1.0 - 0.95), 1e-9);

  // Path end ahead: cruise toward it, then brake.
  const despot::ValuedAction end_lb = lowerValue(start(straightContext(18.0, 0.4)));
  EXPECT_GT(end_lb.value, -1.0);
  EXPECT_LT(end_lb.value, 0.0);
}

TEST_F(VelocityPomdpTest, LowerBoundStaysBelowUpperBound)
{
  despot::Globals::config.discount = 0.95;
  despot::Globals::config.max_policy_sim_len = 20;
  std::unique_ptr<despot::ParticleUpperBound> upper(model.CreateParticleUpperBound("DEFAULT"));
  std::unique_ptr<despot::ParticleLowerBound> lower(model.CreateParticleLowerBound("DEFAULT"));
  std::mt19937 rng(7);
  const auto draw = [&rng](double a, double b) {
      return std::uniform_real_distribution<double>(a, b)(rng);
    };
  for (int k = 0; k < 500; ++k) {
    auto ctx = straightContext(draw(0.0, 19.9), draw(0.0, params.robot.max_speed));
    if (k % 2 == 1) {  // on a trajectory with its own speeds
      std::vector<Vec3> points{Vec3::Zero()};
      std::vector<double> times{0.0};
      while (points.back().x() < 20.0) {
        points.push_back(points.back() + Vec3(0.5, 0.0, 0.0));
        times.push_back(times.back() + 0.5 / draw(0.1, 0.5));
      }
      ctx->path = ReferencePath(points, times);
      ctx->robot_speed = std::min(ctx->robot_speed, ctx->path.speedLimitAt(ctx->robot_progress));
    }
    for (int i = 0; i < 3; ++i) {
      ctx->agents.push_back(
        agent(
          Vec3(ctx->robot_progress + draw(-2.0, 4.0), draw(-3.0, 3.0), draw(-0.5, 0.5)),
          Vec3(draw(-0.5, 0.5), draw(-0.5, 0.5), 0.0)));
    }
    VelocityState s = start(ctx, {0, 0, 0});
    s.weight = 1.0;
    std::vector<despot::State *> particles{&s};
    const despot::ValuedAction lb = lower->Value(particles);
    ASSERT_TRUE(std::isfinite(lb.value));
    ASSERT_GE(lb.action, 0);
    ASSERT_LT(lb.action, VelocityPomdp::kNumSpeedActions);
    EXPECT_LE(lb.value, upper->Value(s) + 1e-9) << s.text();
  }
}

TEST_F(VelocityPomdpTest, RolloutsOfSeveralThreadsDoNotDisturbEachOther)
{
  // The search threads share one rollout bound and start from different depths of the tree. What
  // one is doing must not change the values of the others.
  despot::Globals::config.discount = 0.95;
  despot::Globals::config.max_policy_sim_len = 20;
  constexpr int kDepth = 12;
  auto ctx = straightContext(5.0, 0.4);
  ctx->agents.push_back(agent(Vec3(7.5, -2.5, 0.0), Vec3(0.0, 0.4, 0.0)));
  VelocityState s = start(ctx, {0});
  s.weight = 1.0;
  s.scenario_id = 0;
  std::unique_ptr<despot::ParticleLowerBound> leaf(model.CreateParticleLowerBound("DEFAULT"));
  std::unique_ptr<despot::ScenarioLowerBound> bound(model.CreateRolloutPolicy(leaf.get()));
  const despot::RandomStreams streams(1, kDepth);
  const auto valueFrom = [&](int depth) {
      despot::RandomStreams own(streams);
      own.position(depth);
      despot::History history;
      for (int i = 0; i < depth; ++i) {
        history.Add(VelocityPomdp::kKeep, 0);
      }
      const std::vector<despot::State *> particles{&s};
      return bound->Value(particles, own, history).value;
    };
  const std::vector<int> depths{0, 3, 7, 11};
  std::vector<double> alone;
  for (const int depth : depths) {
    alone.push_back(valueFrom(depth));
  }
  EXPECT_NE(alone.front(), alone.back());

  std::vector<int> differing(depths.size(), 0);
  std::vector<std::thread> threads;
  for (std::size_t i = 0; i < depths.size(); ++i) {
    threads.emplace_back(
      [&, i]() {
        for (int k = 0; k < 2000; ++k) {
          differing[i] += valueFrom(depths[i]) != alone[i] ? 1 : 0;
        }
      });
  }
  for (std::thread & thread : threads) {
    thread.join();
  }
  for (std::size_t i = 0; i < depths.size(); ++i) {
    EXPECT_EQ(differing[i], 0) << "from depth " << depths[i];
  }
}
