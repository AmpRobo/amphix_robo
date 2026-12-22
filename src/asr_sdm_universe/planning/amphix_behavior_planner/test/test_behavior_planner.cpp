// End-to-end planning cycles with the HyP-DESPOT search on the CPU.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

#include "amphix_behavior_planner/behavior_planner.hpp"

namespace avp = amphix::behavior_planner;
using avp::AgentObservation;
using avp::Decision;
using avp::DecisionMode;
using avp::PlannerParams;
using avp::RobotObservation;
using avp::Vec3;
using avp::BehaviorPlanner;
using avp::VelocityPomdp;

namespace
{

PlannerParams testParams()
{
  PlannerParams p;
  p.solver.planning_time = 0.15;
  p.solver.num_threads = 2;
  p.solver.num_scenarios = 30;
  return p;
}

PlannerParams speedOnlyParams()
{
  PlannerParams p = testParams();
  p.model.steering.enabled = false;
  return p;
}

/// Robot on a straight path along +x that executes the decisions as the model predicts them:
/// target speed, offsets and heading at the end of each period.
struct SimRobot
{
  double s = 0.0;
  double lateral = 0.0;
  double vertical = 0.0;
  double yaw = 0.0;
  double pitch = 0.0;
  double v = 0.0;

  Vec3 position() const { return Vec3(s, lateral, vertical); }
  Vec3 heading() const
  {
    return Vec3(
      std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch));
  }

  RobotObservation observe() const
  {
    RobotObservation r;
    r.position = position();
    r.speed = v;
    r.heading = heading();
    return r;
  }

  void apply(const Decision & d, double dt)
  {
    const double distance = 0.5 * (v + d.target_speed) * dt;
    const double yaw_mid = 0.5 * (yaw + d.target_yaw_offset);
    const double pitch_mid = 0.5 * (pitch + d.target_pitch_offset);
    s += distance * std::cos(yaw_mid) * std::cos(pitch_mid);
    lateral = d.target_lateral_offset;
    vertical = d.target_vertical_offset;
    yaw = d.target_yaw_offset;
    pitch = d.target_pitch_offset;
    v = d.target_speed;
  }

  /// Distance between the body segment (rear to front along the heading) and a sphere, radii
  /// removed: < 0 is a collision.
  double gap(const Vec3 & center, double radius, const avp::RobotParams & rp) const
  {
    const Vec3 a = position() - rp.rear_length * heading();
    const Vec3 ab = (rp.rear_length + rp.front_length) * heading();
    const double t = std::clamp((center - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
    return (center - (a + t * ab)).norm() - rp.radius - radius;
  }
};

std::vector<Vec3> straightPath(double length)
{
  return {Vec3(0, 0, 0), Vec3(length, 0, 0)};
}

RobotObservation robotAt(double x, double speed)
{
  RobotObservation r;
  r.position = Vec3(x, 0, 0);
  r.speed = speed;
  return r;
}

AgentObservation standingAgent(std::uint64_t id, const Vec3 & position)
{
  AgentObservation a;
  a.id = id;
  a.position = position;
  a.radius = 0.3;
  return a;
}

}  // namespace

TEST(BehaviorPlanner, OnlyOneInstancePerProcess)
{
  BehaviorPlanner first(testParams());
  EXPECT_THROW(BehaviorPlanner second(testParams()), std::logic_error);
}

TEST(BehaviorPlanner, RejectsBadParameters)
{
  PlannerParams p = testParams();
  p.solver.num_scenarios = 0;
  EXPECT_THROW(BehaviorPlanner planner(p), std::invalid_argument);
  // A steering corridor that reaches past max_path_deviation would end in OFF_PATH.
  p = testParams();
  p.max_path_deviation = p.model.steering.max_lateral_offset;
  EXPECT_THROW(BehaviorPlanner planner(p), std::invalid_argument);
  p = testParams();
  p.model.steering.max_yaw_rate = 0.0;
  EXPECT_THROW(BehaviorPlanner planner(p), std::invalid_argument);
  // The failed construction does not block the next planner.
  BehaviorPlanner ok(testParams());
}

TEST(BehaviorPlanner, StopsWithoutUsablePath)
{
  BehaviorPlanner planner(testParams());
  Decision d = planner.plan(robotAt(0.0, 0.3), {}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kNoPath);
  EXPECT_DOUBLE_EQ(d.target_speed, 0.0);

  planner.setPath(straightPath(10.0));
  RobotObservation far_away = robotAt(5.0, 0.3);
  far_away.position.y() = 3.0;
  d = planner.plan(far_away, {}, 0.3);
  EXPECT_EQ(d.mode, DecisionMode::kOffPath);
  EXPECT_DOUBLE_EQ(d.target_speed, 0.0);
  EXPECT_NEAR(d.lateral_error, 3.0, 1e-9);
}

TEST(BehaviorPlanner, AcceleratesOnFreeRoad)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(20.0));
  const Decision d = planner.plan(robotAt(0.0, 0.0), {}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_EQ(d.action, VelocityPomdp::kAccelerate);
  EXPECT_EQ(d.steering, VelocityPomdp::kCenter);
  EXPECT_GT(d.target_speed, 0.0);
  // On a free road the rollout already reaches the upper bound, so the search may stop early.
  EXPECT_GT(d.search_time, 0.0);
  EXPECT_LT(d.search_time, planner.params().solver.planning_time + 0.05);
  EXPECT_TRUE(std::isfinite(d.value));
}

TEST(BehaviorPlanner, MeasuresPoseInPathFrameAndSteersBack)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(20.0));
  SimRobot robot;
  robot.s = 5.0;
  robot.lateral = 0.4;
  robot.vertical = -0.2;
  robot.yaw = 0.3;  // heading further left
  robot.v = 0.3;
  const Decision d = planner.plan(robot.observe(), {}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_NEAR(d.progress, 5.0, 1e-9);
  EXPECT_NEAR(d.lateral_offset, 0.4, 1e-9);
  EXPECT_NEAR(d.vertical_offset, -0.2, 1e-9);
  EXPECT_NEAR(d.yaw_offset, 0.3, 1e-9);
  EXPECT_NEAR(d.pitch_offset, 0.0, 1e-9);
  EXPECT_NEAR(d.lateral_error, std::hypot(0.4, 0.2), 1e-9);
  // Free road: turn back toward the path.
  EXPECT_EQ(VelocityPomdp::yawDirection(d.steering), -1)
    << VelocityPomdp::steeringName(d.steering);
  EXPECT_LT(d.target_yaw_offset, d.yaw_offset);
  const double dt = planner.params().model.step_duration;
  EXPECT_NEAR(d.yaw_rate, (d.target_yaw_offset - d.yaw_offset) / dt, 1e-9);
}

TEST(BehaviorPlanner, SpeedOnlyCommandsNoSteering)
{
  BehaviorPlanner planner(speedOnlyParams());
  planner.setPath(straightPath(20.0));
  SimRobot robot;
  robot.s = 5.0;
  robot.lateral = 0.4;
  robot.yaw = 0.3;
  robot.v = 0.3;
  const Decision d = planner.plan(robot.observe(), {}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_EQ(d.steering, VelocityPomdp::kCenter);
  EXPECT_DOUBLE_EQ(d.lateral_offset, 0.0);
  EXPECT_DOUBLE_EQ(d.yaw_offset, 0.0);
  EXPECT_DOUBLE_EQ(d.target_lateral_offset, 0.0);
  EXPECT_DOUBLE_EQ(d.yaw_rate, 0.0);
  EXPECT_NEAR(d.lateral_error, 0.4, 1e-9);
}

TEST(BehaviorPlanner, BrakesForObstacleAhead)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(20.0));
  // Clearance 0.25 m at 0.4 m/s: braking now needs 0.2 m, one more step at speed would not stop.
  const Decision d = planner.plan(robotAt(0.0, 0.4), {standingAgent(1, Vec3(1.5, 0, 0))}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_EQ(d.num_agents, 1);
  EXPECT_EQ(d.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(d.target_speed, 0.4);
}

TEST(BehaviorPlanner, IgnoresAgentBesideThePath)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(20.0));
  const Decision d = planner.plan(robotAt(0.0, 0.0), {standingAgent(1, Vec3(1.5, 2.0, 0))}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_EQ(d.action, VelocityPomdp::kAccelerate);
}

TEST(BehaviorPlanner, YieldsToCrossingAgent)
{
  // Agent 2 m left of the path, 2.5 m ahead, walking across at 0.5 m/s.
  auto crossing = [](double t, bool will_cross) {
      AgentObservation a;
      a.id = 5;
      a.radius = 0.3;
      if (will_cross) {
        a.position = Vec3(2.5, 2.0 - 0.5 * t, 0);
        a.velocity = Vec3(0, -0.5, 0);
        a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(2.5, 3, 0), Vec3(2.5, -5, 0)});
      } else {
        a.position = Vec3(2.5, 2.0 + 0.5 * t, 0);
        a.velocity = Vec3(0, 0.5, 0);
        a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(2.5, 1, 0), Vec3(2.5, 9, 0)});
      }
      a.path_confidences = {1.0};
      return a;
    };

  Decision away;
  Decision across;
  {
    BehaviorPlanner planner(testParams());
    planner.setPath(straightPath(20.0));
    away = planner.plan(robotAt(0.0, 0.2), {crossing(0.0, false)}, 0.0);
  }
  {
    BehaviorPlanner planner(testParams());
    planner.setPath(straightPath(20.0));
    across = planner.plan(robotAt(0.0, 0.2), {crossing(0.0, true)}, 0.0);
  }
  EXPECT_EQ(away.action, VelocityPomdp::kAccelerate);
  EXPECT_LT(across.value, away.value);
}

TEST(BehaviorPlanner, ClosedLoopLetsCrossingAgentPass)
{
  // The robot drives at its target speed on the path (no steering); an agent crosses 2.5 m
  // ahead at 0.5 m/s.
  BehaviorPlanner planner(speedOnlyParams());
  planner.setPath(straightPath(20.0));
  const auto & robot_params = planner.params().model.robot;
  const double dt = planner.params().model.step_duration;

  double x = 0.0;
  double v = 0.3;
  AgentObservation agent;
  agent.id = 3;
  agent.radius = 0.3;
  agent.position = Vec3(2.5, 2.5, 0);
  agent.velocity = Vec3(0, -0.5, 0);
  agent.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(2.5, 3, 0), Vec3(2.5, -6, 0)});
  agent.path_confidences = {1.0};

  double min_gap = 1e9;
  bool stopped = false;
  for (int k = 0; k < 30; ++k) {
    const Decision d = planner.plan(robotAt(x, v), {agent}, k * dt);
    ASSERT_NE(d.mode, DecisionMode::kEmergencyStop) << "cycle " << k;
    const double v_next = d.target_speed;
    x += 0.5 * (v + v_next) * dt;
    v = v_next;
    agent.position.y() -= 0.5 * dt;

    // Gap between the robot body (a segment on the x axis) and the agent, radii removed.
    const double dx = std::max(
      {agent.position.x() - (x + robot_params.front_length),
        (x - robot_params.rear_length) - agent.position.x(), 0.0});
    const double gap = std::hypot(dx, agent.position.y()) - robot_params.radius - agent.radius;
    min_gap = std::min(min_gap, gap);
    stopped = stopped || v <= planner.params().model.stop_speed;
  }
  // Waits in front of the crossing (about collision_margin away), then drives through it.
  EXPECT_GT(min_gap, 0.0);
  EXPECT_TRUE(stopped);
  EXPECT_GT(x, 2.5);
}

TEST(BehaviorPlanner, ClosedLoopSteersAroundStandingAgent)
{
  // An agent stands on the path 3 m ahead. Without steering the robot can only wait behind it;
  // with steering it goes around and comes back toward the path.
  const AgentObservation blocker = standingAgent(4, Vec3(4.0, 0, 0));
  const auto run = [&](const PlannerParams & params, int cycles, double * min_gap,
      double * max_offset) {
      BehaviorPlanner planner(params);
      planner.setPath(straightPath(20.0));
      const double dt = params.model.step_duration;
      SimRobot robot;
      robot.s = 1.0;
      robot.v = 0.3;
      *min_gap = 1e9;
      *max_offset = 0.0;
      for (int k = 0; k < cycles; ++k) {
        const Decision d = planner.plan(robot.observe(), {blocker}, k * dt);
        EXPECT_NE(d.mode, DecisionMode::kEmergencyStop) << "cycle " << k;
        robot.apply(d, dt);
        *min_gap = std::min(
          *min_gap, robot.gap(blocker.position, blocker.radius, params.model.robot));
        *max_offset = std::max(*max_offset, std::hypot(robot.lateral, robot.vertical));
      }
      return robot;
    };

  double gap = 0.0;
  double offset = 0.0;
  const SimRobot waited = run(speedOnlyParams(), 30, &gap, &offset);
  EXPECT_GT(gap, 0.0);
  EXPECT_DOUBLE_EQ(offset, 0.0);
  EXPECT_LT(waited.s, blocker.position.x() - 1.0);
  EXPECT_LT(waited.v, 0.05);

  const SimRobot passed = run(testParams(), 45, &gap, &offset);
  EXPECT_GT(gap, 0.0);
  EXPECT_GT(offset, 0.4);
  EXPECT_GT(passed.s, blocker.position.x() + 1.0);
  EXPECT_LT(std::hypot(passed.lateral, passed.vertical), offset);
}

TEST(BehaviorPlanner, EmergencyStopAndGoal)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(10.0));

  // Agent already overlapping the robot body.
  Decision d = planner.plan(robotAt(2.0, 0.3), {standingAgent(1, Vec3(2.8, 0, 0))}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kEmergencyStop);
  EXPECT_DOUBLE_EQ(d.target_speed, 0.0);

  // At the end of the path: brake.
  d = planner.plan(robotAt(9.9, 0.2), {}, 0.4);
  EXPECT_EQ(d.mode, DecisionMode::kGoalReached);
  EXPECT_EQ(d.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(d.target_speed, 0.2);
}

TEST(BehaviorPlanner, ConsecutiveCyclesUpdateBelief)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(20.0));
  const double dt = planner.params().model.step_duration;
  AgentObservation a = standingAgent(9, Vec3(6, 3, 0));
  a.velocity = Vec3(0.4, 0, 0);
  a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(6, 3, 0), Vec3(16, 3, 0)});
  a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(6, 3, 0), Vec3(6, 13, 0)});
  a.path_confidences = {0.5, 0.5};
  for (int k = 0; k < 4; ++k) {
    a.position = Vec3(6 + 0.4 * dt * k, 3, 0);
    planner.plan(robotAt(0.4 * dt * k, 0.0), {a}, k * dt);
  }
  const auto probs = planner.tracker().probabilities(9);
  ASSERT_EQ(probs.size(), 4u);
  EXPECT_GT(probs[0], probs[1]);
  ASSERT_TRUE(planner.lastContext());
  EXPECT_EQ(planner.lastContext()->agents.size(), 1u);
}
