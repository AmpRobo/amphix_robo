#include <gtest/gtest.h>

#include <despot/core/globals.h>

#include <memory>
#include <vector>

#include "amphix_behavior_planner/intention_belief.hpp"
#include "amphix_behavior_planner/velocity_pomdp.hpp"

namespace avp = amphix::velocity_planner;
using avp::AgentContext;
using avp::IntentionTracker;
using avp::ModelParams;
using avp::PlanningContext;
using avp::ReferencePath;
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
  // Reach of the body along x from the reference point: front 0.5, rear 0.5;
  // collision distance 0.25 + 0.3 + 0.2 = 0.75.
  ctx->agents.push_back(agent(Vec3(6.2, 0.0, 0.0), Vec3::Zero()));   // 0.7 from the front
  ctx->agents.push_back(agent(Vec3(5.0, 0.8, 0.0), Vec3::Zero()));   // 0.8 to the side
  ctx->agents.push_back(agent(Vec3(5.0, 0.0, 1.0), Vec3::Zero()));   // 1 m above
  VelocityState s = start(ctx, {0, 0, 0});

  EXPECT_NEAR(model.clearance(s, 0), -0.05, 1e-9);
  EXPECT_NEAR(model.clearance(s, 1), 0.05, 1e-9);
  EXPECT_NEAR(model.clearance(s, 2), 0.25, 1e-9);
  int hit = -1;
  EXPECT_TRUE(model.inCollision(s, &hit));
  EXPECT_EQ(hit, 0);
}

TEST_F(VelocityPomdpTest, StepIntoAgentIsTerminalCrash)
{
  auto ctx = straightContext(5.0, 0.4);
  ctx->agents.push_back(agent(Vec3(6.3, 0.0, 0.0), Vec3::Zero()));  // clearance 0.05
  VelocityState s = start(ctx, {1});  // constant velocity, standing still
  double reward = 0.0;
  despot::OBS_TYPE obs = 0;
  EXPECT_TRUE(model.Step(s, 0.5, VelocityPomdp::kKeep, reward, obs));
  EXPECT_LT(reward, model.crashPenalty(0.4) + 1e-9);
}

TEST_F(VelocityPomdpTest, StoppedRobotDoesNotCrash)
{
  auto ctx = straightContext(5.0, 0.0);
  // Walks into the robot.
  ctx->agents.push_back(agent(Vec3(6.4, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0)));
  VelocityState s = start(ctx, {0});
  double reward = 0.0;
  despot::OBS_TYPE obs = 0;
  EXPECT_FALSE(model.Step(s, 0.5, VelocityPomdp::kKeep, reward, obs));
  EXPECT_GT(reward, -1.0);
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

  // Agent standing in the corridor just ahead: brake.
  auto ctx = straightContext(0.0, 0.4);
  ctx->agents.push_back(agent(Vec3(1.5, 0.2, 0.0), Vec3::Zero()));
  EXPECT_EQ(model.rolloutAction(start(ctx, {1})), VelocityPomdp::kDecelerate);

  // Same agent well to the side: ignored.
  auto side = straightContext(0.0, 0.0);
  side->agents.push_back(agent(Vec3(1.5, 3.0, 0.0), Vec3::Zero()));
  EXPECT_EQ(model.rolloutAction(start(side, {1})), VelocityPomdp::kAccelerate);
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
  ctx->agents.push_back(agent(Vec3(1.3, 0.0, 0.0), Vec3(-0.5, 0.0, 0.0)));
  VelocityState blocked = start(ctx, {1});
  blocked.weight = 1.0;
  std::vector<despot::State *> particles{&blocked};
  const despot::ValuedAction lb = lower->Value(particles);
  EXPECT_EQ(lb.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(lb.value, -100.0);
  EXPECT_LE(lb.value, upper->Value(blocked));
}
