#include <gtest/gtest.h>

#include <despot/core/globals.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "amphix_behavior_planner/intention_belief.hpp"
#include "amphix_behavior_planner/velocity_pomdp.hpp"

namespace avp = amphix::behavior_planner;
using avp::AgentContext;
using avp::IntentionTracker;
using avp::ModelParams;
using avp::PlanningContext;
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

  // Agent standing in the corridor just ahead: brake. Going straight, the rollout does not
  // start a swerve of its own.
  auto ctx = straightContext(0.0, 0.4);
  ctx->agents.push_back(agent(Vec3(1.5, 0.2, 0.0), Vec3::Zero()));
  EXPECT_EQ(model.rolloutAction(start(ctx, {1})), VelocityPomdp::kDecelerate);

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
  ctx->agents.push_back(agent(Vec3(1.3, 0.0, 0.0), Vec3(-0.5, 0.0, 0.0)));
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

