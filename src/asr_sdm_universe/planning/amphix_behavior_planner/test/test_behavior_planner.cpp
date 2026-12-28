// End-to-end planning cycles with the HyP-DESPOT search on the CPU.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "amphix_behavior_planner/behavior_planner.hpp"

namespace avp = amphix::behavior_planner;
using avp::AgentObservation;
using avp::Decision;
using avp::DecisionMode;
using avp::PlannerParams;
using avp::ReferencePath;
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
  p = testParams();
  p.command_latency = -0.1;
  EXPECT_THROW(BehaviorPlanner planner(p), std::invalid_argument);
  p = testParams();
  p.model.body.num_joints = 13;  // more corners than there is room for in a state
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
  const Decision d = planner.plan(robotAt(0.0, 0.4), {standingAgent(1, Vec3(1.1, 0, 0))}, 0.0);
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
  double slowest = v;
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
    slowest = std::min(slowest, v);
  }
  // Holds back in front of the crossing until the agent has passed, then drives through it.
  EXPECT_GT(min_gap, 0.5 * planner.params().model.collision_margin);
  EXPECT_LT(slowest, 0.2);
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
  // The nose stops outside of the margin: 0.35 m, and the radii.
  EXPECT_LT(waited.s, blocker.position.x() - 0.85);
  EXPECT_LT(waited.v, 0.05);

  const SimRobot passed = run(testParams(), 45, &gap, &offset);
  EXPECT_GT(gap, 0.0);
  EXPECT_GT(offset, 0.4);
  EXPECT_GT(passed.s, blocker.position.x() + 1.0);
  EXPECT_LT(std::hypot(passed.lateral, passed.vertical), offset);
}

TEST(BehaviorPlanner, CommandsFollowOnFromThePreviousOne)
{
  PlannerParams p = speedOnlyParams();
  p.command_latency = 0.25;
  BehaviorPlanner planner(p);
  planner.setPath(straightPath(20.0));
  const double step = p.model.robot.deceleration * p.model.step_duration;

  // The first command has none to follow: the robot keeps its speed until then.
  const AgentObservation blocker = standingAgent(1, Vec3(1.2, 0, 0));
  const Decision first = planner.plan(robotAt(0.0, 0.4), {blocker}, 0.0);
  ASSERT_EQ(first.action, VelocityPomdp::kDecelerate);
  EXPECT_NEAR(first.start_speed, 0.4, 1e-9);
  EXPECT_NEAR(first.target_speed, 0.4 - step, 1e-9);

  // One cycle later it has braked for the rest of that cycle only. By the time the next command
  // acts it is at the first one's target, and braking on has to go below that.
  const double dt = p.model.step_duration;
  const double v = 0.4 - p.model.robot.deceleration * (dt - p.command_latency);
  const Decision second = planner.plan(robotAt(0.13, v), {blocker}, dt);
  EXPECT_NEAR(second.current_speed, v, 1e-9);
  EXPECT_NEAR(second.start_speed, first.target_speed, 1e-9);
  ASSERT_EQ(second.action, VelocityPomdp::kDecelerate);
  EXPECT_NEAR(second.target_speed, first.target_speed - step, 1e-9);
}

TEST(BehaviorPlanner, DoesNotHoldBackTheTrajectory)
{
  // The trajectory speeds up slowly, from 0.1 to 0.3 m/s over 10 m. A target at the present speed
  // would keep the robot from going along.
  std::vector<Vec3> points{Vec3::Zero()};
  std::vector<double> times{0.0};
  while (points.back().x() < 20.0) {
    const double v = std::min(0.1 + 0.02 * points.back().x(), 0.3);
    points.push_back(points.back() + Vec3(0.1, 0.0, 0.0));
    times.push_back(times.back() + 0.1 / v);
  }
  BehaviorPlanner planner(speedOnlyParams());
  planner.setPath(points, times);
  const ReferencePath path(points, times);
  double t = 0.0;
  for (const double x : {1.0, 4.0, 8.0}) {
    const Decision d = planner.plan(robotAt(x, path.speedLimitAt(x)), {}, t += 0.33);
    EXPECT_EQ(d.mode, DecisionMode::kPomdp);
    EXPECT_GT(d.target_speed, path.speedLimitAt(x + 0.3)) << VelocityPomdp::actionName(d.action);
    EXPECT_NEAR(d.value, 0.0, 0.1);  // nothing better to be had
  }
}

TEST(BehaviorPlanner, SearchThreadsAgreeOnADistantCollision)
{
  // The trajectory gets slow behind the crossing at x = 5. The head would be past it long before
  // the agent, which comes after 10 s, but the tail would not. The robot has to stop now.
  std::vector<Vec3> points{Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(5.5, 0, 0), Vec3(20, 0, 0)};
  std::vector<double> times{0.0, 12.5, 14.5, 14.5 + 14.5 / 0.15};
  const Vec3 velocity(0.0, 0.4, 0.0);
  AgentObservation agent = standingAgent(1, Vec3(5, 0, 0) - 10.0 * velocity);
  agent.velocity = velocity;
  agent.predicted_paths.emplace_back(
    std::vector<Vec3>{agent.position, agent.position + 20.0 * velocity});
  agent.path_confidences = {1.0};
  for (const int threads : {1, 4}) {
    PlannerParams p = speedOnlyParams();
    p.solver.num_threads = threads;
    p.solver.num_scenarios = 50;
    BehaviorPlanner planner(p);
    planner.setPath(points, times);
    const Decision d = planner.plan(robotAt(3.95, 0.4), {agent}, 0.0);
    EXPECT_EQ(d.action, VelocityPomdp::kDecelerate) << threads << " threads";
    EXPECT_LT(d.value, -4.0) << threads << " threads";  // what waiting costs
  }
}

TEST(BehaviorPlanner, DoesNotCreepBelowTheStopSpeed)
{
  BehaviorPlanner planner(speedOnlyParams());
  planner.setPath(straightPath(20.0));
  // 5 cm in front of the collision zone, all but stopped: whatever keeps it there is a stop.
  const Decision d = planner.plan(robotAt(0.0, 0.01), {standingAgent(1, Vec3(0.9, 0, 0))}, 0.0);
  ASSERT_NE(d.action, VelocityPomdp::kAccelerate);
  EXPECT_DOUBLE_EQ(d.target_speed, 0.0);
}

TEST(BehaviorPlanner, BrakesWhenItWillStartInTheCollisionZone)
{
  PlannerParams p = speedOnlyParams();
  p.command_latency = 0.25;
  BehaviorPlanner planner(p);
  planner.setPath(straightPath(20.0));
  // The zone starts at 0.85 m from the reference point: 5 cm to go, 10 cm travelled until then.
  Decision d = planner.plan(robotAt(0.0, 0.4), {standingAgent(1, Vec3(0.9, 0, 0))}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_EQ(d.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(d.target_speed, 0.4);
  EXPECT_TRUE(std::isnan(d.value));
}

TEST(BehaviorPlanner, ClosedLoopWithLatencyStopsOutsideTheCollisionZone)
{
  // The robot drives at 0.4 m/s toward a standing agent, and every command takes effect 0.25 s
  // after the observation it is based on, as behind a 0.25 s search.
  constexpr double kLatency = 0.25;
  const AgentObservation blocker = standingAgent(4, Vec3(4.0, 0, 0));
  struct Result
  {
    double clearance;  // to the collision zone
    double speed;
    int emergency_stops = 0;
  };
  const auto run = [&](double compensated_latency) {
      PlannerParams params = speedOnlyParams();
      params.command_latency = compensated_latency;
      BehaviorPlanner planner(params);
      planner.setPath(straightPath(20.0));
      const avp::RobotParams & rp = params.model.robot;
      const double zone = rp.front_length + rp.radius + blocker.radius +
        params.model.collision_margin;
      constexpr int kSubsteps = 100;
      const double h = params.model.step_duration / kSubsteps;
      const int delay = static_cast<int>(std::lround(kLatency / h));

      Result result;
      double x = 1.0;
      double v = 0.4;
      double target = 0.4;
      for (int cycle = 0; cycle < 24; ++cycle) {
        const Decision d =
          planner.plan(robotAt(x, v), {blocker}, cycle * params.model.step_duration);
        result.emergency_stops += d.mode == DecisionMode::kEmergencyStop ? 1 : 0;
        for (int i = 0; i < kSubsteps; ++i) {
          if (i == delay) {
            target = d.target_speed;
          }
          const double v_next = target < v ? std::max(target, v - rp.deceleration * h) :
            std::min(target, v + rp.acceleration * h);
          x += 0.5 * (v + v_next) * h;
          v = v_next;
        }
      }
      result.clearance = blocker.position.x() - x - zone;
      result.speed = v;
      return result;
    };

  const Result late = run(0.0);
  const Result compensated = run(kLatency);
  RecordProperty("clearance_without", std::to_string(late.clearance));
  RecordProperty("clearance_with", std::to_string(compensated.clearance));
  EXPECT_LT(late.clearance, 0.0);
  EXPECT_GT(late.emergency_stops, 0);
  EXPECT_GE(compensated.clearance, 0.0);
  EXPECT_EQ(compensated.emergency_stops, 0);
  EXPECT_LT(compensated.speed, 0.05);
  // Waits close behind the agent, not somewhere down the path.
  EXPECT_LT(compensated.clearance, 0.4);
}

TEST(BehaviorPlanner, EmergencyStopAndGoal)
{
  BehaviorPlanner planner(testParams());
  planner.setPath(straightPath(10.0));

  // Agent right in front of the nose.
  Decision d = planner.plan(robotAt(2.0, 0.3), {standingAgent(1, Vec3(2.8, 0, 0))}, 0.0);
  EXPECT_EQ(d.mode, DecisionMode::kEmergencyStop);
  EXPECT_DOUBLE_EQ(d.target_speed, 0.0);

  // Touching the tail, a metre behind the head.
  d = planner.plan(robotAt(2.0, 0.3), {standingAgent(1, Vec3(1.0, 0.3, 0))}, 0.2);
  EXPECT_EQ(d.mode, DecisionMode::kEmergencyStop);

  // Close beside the tail: stopping would only keep it there.
  d = planner.plan(robotAt(2.0, 0.3), {standingAgent(1, Vec3(1.0, 0.65, 0))}, 0.3);
  EXPECT_EQ(d.mode, DecisionMode::kPomdp);
  EXPECT_NE(d.action, VelocityPomdp::kDecelerate);

  // At the end of the path: brake.
  d = planner.plan(robotAt(9.9, 0.2), {}, 0.4);
  EXPECT_EQ(d.mode, DecisionMode::kGoalReached);
  EXPECT_EQ(d.action, VelocityPomdp::kDecelerate);
  EXPECT_LT(d.target_speed, 0.2);
}

TEST(BehaviorPlanner, KnowsWhereTheBodyIsOnANewPath)
{
  PlannerParams p = speedOnlyParams();
  p.solver.planning_time = 0.02;
  BehaviorPlanner planner(p);
  planner.setPath(straightPath(5.0));
  const double dt = p.model.step_duration;
  double t = 0.0;
  for (double x = 1.0; x < 3.01; x += 0.1, t += dt) {
    planner.plan(robotAt(x, 0.3), {}, t);
  }
  // From here on along +y. The body is still on the old path.
  planner.setPath({Vec3(3, 0, 0), Vec3(3, 8, 0)});
  RobotObservation turned = robotAt(3.0, 0.3);
  turned.position.y() = 0.1;
  turned.heading = Vec3::UnitY();
  const Decision behind = planner.plan(turned, {standingAgent(1, Vec3(3, -0.9, 0))}, t);
  EXPECT_EQ(behind.mode, DecisionMode::kPomdp) << "straight behind the head is nobody's body";
  const Decision at_tail = planner.plan(turned, {standingAgent(2, Vec3(2.1, -0.3, 0))}, t + dt);
  EXPECT_EQ(at_tail.mode, DecisionMode::kEmergencyStop);

  // Put elsewhere: the old track means nothing there.
  RobotObservation moved = robotAt(3.0, 0.0);
  moved.position.y() = 5.0;
  moved.heading = Vec3::UnitY();
  const Decision elsewhere =
    planner.plan(moved, {standingAgent(3, Vec3(2.1, -0.3, 0))}, t + 2.0 * dt);
  EXPECT_EQ(elsewhere.mode, DecisionMode::kPomdp);
}

TEST(BehaviorPlanner, KnowsWhereTheBodyIsFromTheJointAngles)
{
  PlannerParams p = speedOnlyParams();
  p.solver.planning_time = 0.02;
  RobotObservation bent = robotAt(5.0, 0.3);
  bent.heading = Vec3::UnitX();
  bent.joint_angles = {0.0, 0.0, 0.6, 0.0, 0.4, 0.0};
  const amphix::body_model::BodyModel body(p.model.body);
  const Vec3 tail =
    body.corners(bent.position, amphix::body_model::headFrame(bent.heading), bent.joint_angles)
    .back();
  ASSERT_LT(tail.y(), -0.2);
  // Beside the tail, clear of a body that lies on the path.
  const AgentObservation agent = standingAgent(1, tail + Vec3(0.0, -0.3, 0.0));
  {
    BehaviorPlanner planner(p);
    planner.setPath(straightPath(20.0));
    const Decision known = planner.plan(bent, {agent}, 0.0);
    EXPECT_TRUE(known.jointed_body);
    EXPECT_EQ(known.mode, DecisionMode::kEmergencyStop);
    // The body moves with the head where that is off the path.
    RobotObservation beside = bent;
    beside.position.y() = 0.2;
    planner.plan(beside, {}, 0.3);
    ASSERT_NE(planner.lastContext()->body, nullptr);
    EXPECT_NEAR(
      planner.lastContext()->body->pointAt(5.0, body.params().front_length).y(), 0.2, 1e-9);
    EXPECT_NEAR(planner.lastContext()->body->pointAt(7.0, 0.0).y(), 0.0, 0.01);

    for (const std::size_t count : {0U, 4U}) {  // unknown, or of another robot
      RobotObservation unknown = bent;
      unknown.joint_angles.resize(count);
      const Decision on_path = planner.plan(unknown, {agent}, 1.0);
      EXPECT_FALSE(on_path.jointed_body);
      EXPECT_EQ(on_path.mode, DecisionMode::kPomdp);
    }
  }
  // Steering leaves the path the shapes would be predicted for.
  p.model.steering.enabled = true;
  BehaviorPlanner steering(p);
  steering.setPath(straightPath(20.0));
  EXPECT_FALSE(steering.plan(bent, {agent}, 0.0).jointed_body);
}

TEST(BehaviorPlanner, ClosedLoopKeepsTheBodyOutOfACrossing)
{
  // An agent crosses at x = 5 at 0.4 m/s, on the path `delay` seconds after the start, and does
  // not look out for the robot. The nose would be there after 5 s, the tail 3 s later. Whether the
  // robot goes first or waits, moving or stopped, nothing of its body may be touched. `slow` is
  // the speed of its trajectory from the crossing on, which no command makes faster.
  const auto run = [](double delay, double slow, double * time) {
      PlannerParams params = speedOnlyParams();
      params.solver.planning_time = 0.1;
      BehaviorPlanner planner(params);
      const ReferencePath path(
        {Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(20, 0, 0)}, {0.0, 12.5, 12.5 + 15.0 / slow});
      planner.setPath(path.points(), {0.0, 12.5, 12.5 + 15.0 / slow});
      const avp::RobotParams & rp = params.model.robot;
      const double dt = params.model.step_duration;
      const Vec3 velocity(0.0, 0.4, 0.0);
      double x = 2.9;
      double v = 0.4;
      double min_gap = std::numeric_limits<double>::infinity();
      int cycle = 0;
      for (; cycle < 60 && x - rp.rear_length < 5.4; ++cycle) {
        AgentObservation agent = standingAgent(1, Vec3(5.0, 0.0, 0.0));
        agent.position += (cycle * dt - delay) * velocity;
        agent.velocity = velocity;
        agent.predicted_paths.emplace_back(
          std::vector<Vec3>{agent.position, agent.position + 10.0 * velocity});
        agent.path_confidences = {1.0};
        const Decision d = planner.plan(robotAt(x, v), {agent}, cycle * dt);
        const double next = std::min(d.target_speed, path.speedLimitAt(x + v * dt));
        constexpr int kSubsteps = 10;
        for (int i = 1; i <= kSubsteps; ++i) {
          const double h = dt * i / kSubsteps;
          const double nose = x + rp.front_length + h * (v + 0.5 * h / dt * (next - v));
          const Vec3 at = agent.position + h * velocity;
          const double beside =
            std::max({at.x() - nose, nose - rp.front_length - rp.rear_length - at.x(), 0.0});
          min_gap = std::min(min_gap, std::hypot(beside, at.y()) - rp.radius - agent.radius);
        }
        x += 0.5 * (v + next) * dt;
        v = next;
      }
      *time = cycle * dt;
      return min_gap;
    };
  for (const double delay : {3.0, 5.5, 7.0, 8.0, 9.0, 12.0}) {
    double time = 0.0;
    const double gap = run(delay, 0.4, &time);
    EXPECT_GT(gap, 0.05) << "crossing after " << delay << " s";
    EXPECT_LT(time, 19.0) << "crossing after " << delay << " s";
  }
  // Going first would just work out at 0.4 m/s, but not at the speed the robot really has there.
  for (const double delay : {9.0, 10.0, 11.0}) {
    double time = 0.0;
    EXPECT_GT(run(delay, 0.25, &time), 0.05) << "slower, crossing after " << delay << " s";
  }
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
