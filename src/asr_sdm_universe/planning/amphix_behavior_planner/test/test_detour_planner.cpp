#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include "amphix_behavior_planner/detour_planner.hpp"
#include "amphix_behavior_planner/intention_belief.hpp"

namespace avp = amphix::behavior_planner;
using avp::AgentContext;
using avp::AgentObservation;
using avp::BeliefParams;
using avp::Corridor;
using avp::Detour;
using avp::DetourParams;
using avp::DetourPlanner;
using avp::IntentionTracker;
using avp::ModelParams;
using avp::PlanningContext;
using avp::ReferencePath;
using avp::Vec3;
using avp::VelocityPomdp;

namespace
{

constexpr double kRadius = 0.1 + 0.3 + 0.35;  // robot, agent, margin

AgentContext standing(const Vec3 & position, const Vec3 & velocity = Vec3::Zero())
{
  AgentContext a;
  a.observation.id = 1;
  a.observation.position = position;
  a.observation.velocity = velocity;
  a.observation.radius = 0.3;
  a.intentions = IntentionTracker::intentionsOf(a.observation);
  a.probabilities = IntentionTracker(ModelParams(), BeliefParams()).prior(a.observation);
  return a;
}

/// Walks at `velocity`, also by the predicted path, which is as likely as BeliefParams make it.
AgentContext walking(const Vec3 & position, const Vec3 & velocity)
{
  AgentContext a = standing(position, velocity);
  a.observation.predicted_paths.emplace_back(
    std::vector<Vec3>{position, position + 10.0 * velocity});
  a.observation.path_confidences = {1.0};
  a.intentions = IntentionTracker::intentionsOf(a.observation);
  a.probabilities = IntentionTracker(ModelParams(), BeliefParams()).prior(a.observation);
  return a;
}

/// Closest that an agent keeping its velocity comes to the body, without the radii, while the head
/// drives along the guide, `delay` seconds later than at full speed.
double closestApproach(const Detour & detour, const AgentContext & agent, double delay = 0.0)
{
  std::vector<Vec3> points;
  const Vec3 first = detour.guide[1] - detour.guide[0];
  points.push_back(detour.guide.front() - 1.2 * first.normalized());  // the body on the path before
  points.insert(points.end(), detour.guide.begin(), detour.guide.end());
  const Vec3 last = points.back() - points[points.size() - 2];
  points.push_back(points.back() + 10.0 * last.normalized());         // and after
  const ReferencePath path(points);
  double closest = std::numeric_limits<double>::infinity();
  for (double t = 0.0; t < 40.0; t += 0.1) {
    const double head = 1.2 + 0.4 * std::max(t - delay, 0.0);
    const Vec3 p = agent.observation.position + t * agent.observation.velocity;
    for (double s = head - 1.1; s <= head + 0.1; s += 0.05) {
      closest = std::min(closest, (path.positionAt(s) - p).norm());
    }
  }
  return closest;
}

/// Robot at x = 1 on a straight path along +x, at full speed.
PlanningContext contextWith(std::vector<AgentContext> agents, double length = 30.0)
{
  PlanningContext ctx;
  ctx.path = ReferencePath({Vec3(0, 0, 0), Vec3(length, 0, 0)});
  ctx.robot_progress = 1.0;
  ctx.robot_speed = 0.4;
  ctx.agents = std::move(agents);
  return ctx;
}

Corridor corridor(double left, double right, double up = 0.5, double down = 0.5)
{
  Corridor c;
  c.spacing = 0.25;
  c.bounds.assign(60, Corridor::Bounds{left, right, up, down});
  return c;
}

class DetourPlannerTest : public ::testing::Test
{
protected:
  DetourPlannerTest() : planner(ModelParams(), params, 0.95, 42) {}

  /// The side asked for after enough cycles in the same situation.
  int sideFor(const PlanningContext & ctx, const Corridor & c, std::uint32_t closed = 0)
  {
    planner.reset();
    int side = VelocityPomdp::kCenter;
    for (int k = 0; k < params.commit_cycles; ++k) {
      const auto detour = planner.plan(ctx, c, closed);
      side = detour ? detour->side : VelocityPomdp::kCenter;
    }
    return side;
  }

  DetourParams params;
  DetourPlanner planner;
};

}  // namespace

TEST_F(DetourPlannerTest, RejectsBadParameters)
{
  DetourParams p;
  p.commit_cycles = 0;
  EXPECT_THROW(DetourPlanner(ModelParams(), p, 0.95, 1), std::invalid_argument);
  p = DetourParams();
  p.lookahead = 0.0;
  EXPECT_THROW(DetourPlanner(ModelParams(), p, 0.95, 1), std::invalid_argument);
  p = DetourParams();
  p.timing_margin = -1.0;
  EXPECT_THROW(DetourPlanner(ModelParams(), p, 0.95, 1), std::invalid_argument);
  p = DetourParams();
  p.urgent_margin = -0.1;
  EXPECT_THROW(DetourPlanner(ModelParams(), p, 0.95, 1), std::invalid_argument);
}

TEST_F(DetourPlannerTest, NothingToGoAround)
{
  const Corridor wide = corridor(1.0, 1.0);
  EXPECT_EQ(sideFor(contextWith({}), wide), VelocityPomdp::kCenter);
  // Beside the path, behind the robot, and further ahead than the lookahead.
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(5, 1.0, 0))}), wide), VelocityPomdp::kCenter);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(0.2, 0, 0))}), wide), VelocityPomdp::kCenter);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(8, 0, 0))}), wide), VelocityPomdp::kCenter);
  EXPECT_FALSE(planner.status().blocked);
}

TEST_F(DetourPlannerTest, LeavesAloneAgentsThatWillBeGone)
{
  const Corridor wide = corridor(1.0, 1.0);
  // On the path now, but walking across it, or away faster than the robot follows.
  EXPECT_EQ(
    sideFor(contextWith({walking(Vec3(5, 0, 0), Vec3(0, 0.4, 0))}), wide), VelocityPomdp::kCenter);
  EXPECT_FALSE(planner.status().blocked);
  EXPECT_EQ(
    sideFor(contextWith({walking(Vec3(4, 0, 0), Vec3(0.5, 0, 0))}), wide), VelocityPomdp::kCenter);
  EXPECT_FALSE(planner.status().blocked);
  // Gets to the path after the tail has left.
  sideFor(contextWith({walking(Vec3(3, -6, 0), Vec3(0, 0.4, 0))}), wide);
  EXPECT_FALSE(planner.status().blocked);
}

TEST_F(DetourPlannerTest, SeesWhereAnAgentIsGoingToBeInTheWay)
{
  const Corridor wide = corridor(1.0, 1.0);
  // Beside the path, or beyond the lookahead, but on its way here.
  sideFor(contextWith({walking(Vec3(7, 2.4, 0), Vec3(-0.2, -0.24, 0))}), wide);
  EXPECT_TRUE(planner.status().blocked);
  sideFor(contextWith({walking(Vec3(9, 0, 0), Vec3(-0.4, 0, 0))}), wide);
  EXPECT_TRUE(planner.status().blocked);
  // They would meet more than the lookahead ahead: later.
  sideFor(contextWith({walking(Vec3(13, 0, 0), Vec3(-0.2, 0, 0))}), wide);
  EXPECT_FALSE(planner.status().blocked);
}

TEST_F(DetourPlannerTest, GoesAroundAnOncomingAgentWhereTheyMeet)
{
  const AgentContext agent = walking(Vec3(9, 0, 0), Vec3(-0.4, 0, 0));
  const PlanningContext ctx = contextWith({agent});
  const auto detour = planner.makeDetour(ctx, corridor(1.0, 1.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  EXPECT_NEAR(detour->offset, kRadius + params.clearance, 1e-9);
  // Halfway between them, and back on the path before where the agent is now.
  const auto widest = std::max_element(
    detour->guide.begin(), detour->guide.end(),
    [](const Vec3 & a, const Vec3 & b) {return a.y() < b.y() - 1e-9;});
  EXPECT_NEAR(widest->x(), 4.5, 0.8);
  EXPECT_LT(detour->guide.back().x(), 9.0);
  EXPECT_NE(sideFor(ctx, corridor(1.0, 1.0)), VelocityPomdp::kCenter);
}

TEST_F(DetourPlannerTest, KeepsTheWholeBodyClearOfMovingAgents)
{
  const Vec3 positions[] = {Vec3(9, 0, 0), Vec3(9, 0.4, 0), Vec3(7, 0, 0), Vec3(8, -0.5, 0)};
  const Vec3 velocities[] = {Vec3(-0.2, 0, 0), Vec3(-0.4, 0, 0), Vec3(-0.6, 0, 0),
    Vec3(-0.4, 0.05, 0), Vec3(-0.3, -0.05, 0), Vec3(-0.1, 0, 0)};
  int found = 0;
  for (const Vec3 & position : positions) {
    for (const Vec3 & velocity : velocities) {
      const AgentContext agent = walking(position, velocity);
      for (const int side : {VelocityPomdp::kLeft, VelocityPomdp::kRight}) {
        const auto detour =
          planner.makeDetour(contextWith({agent}), corridor(1.5, 1.5), side);
        if (!detour) {
          continue;
        }
        ++found;
        // On time, and late by less than the timing margin.
        EXPECT_GE(closestApproach(*detour, agent), kRadius - 0.01)
          << "from " << position.transpose() << " at " << velocity.transpose() << " side " << side;
        EXPECT_GE(closestApproach(*detour, agent, 0.8), kRadius - 0.01)
          << "from " << position.transpose() << " at " << velocity.transpose() << " side " << side;
        // The trajectory planner checks the whole path against each place the agent takes, and
        // refuses a detour that comes closer.
        for (std::size_t i = 0; i < detour->keep_out.size(); ++i) {
          for (const Vec3 & p : detour->guide) {
            EXPECT_GE((p - detour->keep_out[i]).norm(), detour->keep_out_radius[i])
              << "from " << position.transpose() << " at " << velocity.transpose() << " side "
              << side;
          }
        }
      }
    }
  }
  EXPECT_GE(found, 30);
}

/// The same with the joints following the head: beside the agent the body is not quite on the path.
TEST_F(DetourPlannerTest, KeepsTheJointedBodyClearOfMovingAgents)
{
  const ModelParams model;
  const amphix::body_model::BodyModel body_model(model.body);
  const std::vector<double> straight(body_model.numAngles(), 0.0);
  int found = 0;
  double most_stray = 0.0;
  for (const double x : {7.0, 8.0, 9.0}) {
    for (const double y : {-0.5, 0.0, 0.4}) {
      for (const double speed : {0.1, 0.2, 0.4, 0.6}) {
        const AgentContext agent = walking(Vec3(x, y, 0), Vec3(-speed, 0, 0));
        PlanningContext ctx = contextWith({agent});
        ctx.body = avp::predictBody(
          body_model, ctx.path, ctx.robot_progress,
          avp::BodyPose{Vec3::Zero(), Vec3::UnitX(), straight});
        for (const int side : {VelocityPomdp::kLeft, VelocityPomdp::kRight}) {
          const auto detour = planner.makeDetour(ctx, corridor(1.5, 1.5), side);
          if (!detour) {
            continue;
          }
          ++found;
          std::vector<Vec3> points = detour->guide;
          points.push_back(points.back() + Vec3(5.0, 0.0, 0.0));
          const ReferencePath path(points);
          const auto body = avp::predictBody(
            body_model, path, 0.0, avp::BodyPose{Vec3::Zero(), Vec3::UnitX(), straight});
          double closest = std::numeric_limits<double>::infinity();
          for (double t = 0.0; 0.4 * t < body->end(); t += 0.1) {
            const Vec3 p = agent.observation.position + t * agent.observation.velocity;
            for (double b = 0.0; b <= body->length(); b += 0.05) {
              const Vec3 q = body->pointAt(0.4 * t, b);
              closest = std::min(closest, (p - q).norm());
              if (0.4 * t > 1.2) {
                most_stray = std::max(most_stray, path.project(q).distance);
              }
            }
          }
          EXPECT_GE(
            closest, model.robot.radius + 0.3 + model.collision_margin - 0.05)
            << "from " << x << ", " << y << " at " << speed << " side " << side;
        }
      }
    }
  }
  EXPECT_GE(found, 30);
  EXPECT_GT(most_stray, 0.02);
}

/// Whether to stay is judged by where the body really is.
TEST_F(DetourPlannerTest, RatesAPathWithTheBodyAsItIs)
{
  const amphix::body_model::BodyModel body_model;
  const avp::BodyPose bent{Vec3::Zero(), Vec3::UnitX(), {0.0, 0.0, 0.6, 0.0, 0.4, 0.0}};
  PlanningContext ctx = contextWith({walking(Vec3(7, 0, 0), Vec3(-0.2, 0, 0))});
  const auto body = avp::predictBody(body_model, ctx.path, ctx.robot_progress, bent);
  const Vec3 tail = body->pointAt(ctx.robot_progress, body->length());
  // Where the tail is dragged past it.
  ctx.agents.push_back(standing(tail + Vec3(0.25, -0.25, 0.0)));
  planner.plan(ctx, corridor(1.0, 1.0), 0);
  ASSERT_TRUE(planner.status().blocked);
  const double on_path = planner.status().stay_value;
  ctx.body = body;
  planner.reset();
  planner.plan(ctx, corridor(1.0, 1.0), 0);
  EXPECT_LT(planner.status().stay_value, on_path - 10.0);
}

TEST_F(DetourPlannerTest, OvertakesOnlyWhereItCanSeeTheEnd)
{
  // At a third of the robot's speed it is left behind within sight, at most of it not.
  const Corridor wide = corridor(1.0, 1.0);
  const AgentContext slow = walking(Vec3(3.5, 0, 0), Vec3(0.13, 0, 0));
  const auto detour = planner.makeDetour(contextWith({slow}), wide, VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  EXPECT_GE(closestApproach(*detour, slow), kRadius - 0.01);
  // It is not in the way there when it catches up with the robot at the end of the path.
  EXPECT_TRUE(planner.makeDetour(contextWith({slow}, 10.0), wide, VelocityPomdp::kLeft));
  const PlanningContext fast = contextWith({walking(Vec3(2.5, 0, 0), Vec3(0.33, 0, 0))});
  EXPECT_FALSE(planner.makeDetour(fast, wide, VelocityPomdp::kLeft));
  EXPECT_EQ(sideFor(fast, wide), VelocityPomdp::kCenter);
  EXPECT_TRUE(planner.status().blocked);
}

TEST_F(DetourPlannerTest, DoesNotFollowAnAgentThatHardlyMoves)
{
  // Noise on its speed must not make it look as if it were walking on.
  for (const double speed : {0.05, 0.1}) {
    EXPECT_NE(
      sideFor(contextWith({walking(Vec3(4, 0, 0), Vec3(speed, 0, 0))}), corridor(1.0, 1.0)),
      VelocityPomdp::kCenter) << speed;
  }
}

TEST_F(DetourPlannerTest, KeepOutsOfMovingAgentsEnd)
{
  const auto still = planner.makeDetour(
    contextWith({standing(Vec3(5, 0, 0))}), corridor(1.0, 1.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(still);
  ASSERT_EQ(still->keep_out_until.size(), 1u);
  EXPECT_TRUE(std::isinf(still->keep_out_until[0]));

  const AgentContext agent = walking(Vec3(9, 0, 0), Vec3(-0.4, 0, 0));
  const auto detour =
    planner.makeDetour(contextWith({agent}), corridor(1.0, 1.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  ASSERT_GT(detour->keep_out.size(), 2u);
  ASSERT_EQ(detour->keep_out.size(), detour->keep_out_radius.size());
  ASSERT_EQ(detour->keep_out.size(), detour->keep_out_until.size());
  for (std::size_t i = 0; i < detour->keep_out.size(); ++i) {
    EXPECT_LE(detour->keep_out_radius[i], kRadius + 1e-9);
    // Not before the agent has been beside the body there: about 10 s from now, and not for long.
    EXPECT_GT(detour->keep_out_until[i], 6.0);
    EXPECT_LT(detour->keep_out_until[i], 16.0);
  }
}

TEST_F(DetourPlannerTest, LeavesOutUnlikelyIntentions)
{
  const Corridor wide = corridor(1.0, 1.0);
  AgentContext agent = walking(Vec3(5, 3, 0), Vec3(0, 0.3, 0));  // walks away from the path
  agent.observation.predicted_paths.emplace_back(
    std::vector<Vec3>{Vec3(5, 3, 0), Vec3(5, 0, 0), Vec3(4, 0, 0)});  // or comes, along it
  agent.intentions = IntentionTracker::intentionsOf(agent.observation);
  ASSERT_EQ(agent.intentions.size(), 4u);
  agent.probabilities = {0.9, 0.05, 0.05, 0.0};
  sideFor(contextWith({agent}), wide);
  EXPECT_FALSE(planner.status().blocked);
  agent.probabilities = {0.7, 0.2, 0.1, 0.0};
  sideFor(contextWith({agent}), wide);
  EXPECT_TRUE(planner.status().blocked);

  // The most likely one counts, however many there are.
  DetourParams strict;
  strict.min_probability = 0.9;
  DetourPlanner choosy(ModelParams(), strict, 0.95, 42);
  choosy.plan(contextWith({walking(Vec3(7, 0, 0), Vec3(-0.4, 0, 0))}), wide, 0);
  EXPECT_TRUE(choosy.status().blocked);
}

TEST_F(DetourPlannerTest, LeavesFastAgentsToTheSpeed)
{
  DetourParams only_standing;
  only_standing.max_agent_speed = 0.15;
  DetourPlanner planner_for_standing(ModelParams(), only_standing, 0.95, 42);
  const Corridor wide = corridor(1.0, 1.0);
  planner_for_standing.plan(contextWith({walking(Vec3(7, 0, 0), Vec3(-0.4, 0, 0))}), wide, 0);
  EXPECT_FALSE(planner_for_standing.status().blocked);
  planner_for_standing.plan(contextWith({standing(Vec3(5, 0, 0))}), wide, 0);
  EXPECT_TRUE(planner_for_standing.status().blocked);
}

TEST_F(DetourPlannerTest, AgentsBeyondTheEndOfThePathAreNotOnIt)
{
  sideFor(contextWith({standing(Vec3(5, 0, 0))}, 4.0), corridor(1.0, 1.0));
  EXPECT_FALSE(planner.status().blocked);
}

TEST_F(DetourPlannerTest, KnowsThatStandingInTheWayIsNoWayOut)
{
  // It walks into the waiting robot. That used to be free.
  PlanningContext ctx = contextWith({walking(Vec3(6, 0, 0), Vec3(-0.4, 0, 0))});
  ctx.robot_speed = 0.0;
  sideFor(ctx, corridor(1.0, 1.0));
  EXPECT_LT(planner.status().stay_value, -90.0);
  EXPECT_GT(planner.status().best_value, -10.0);
}

TEST_F(DetourPlannerTest, AsksAtOnceWhenItIsUrgent)
{
  const Corridor wide = corridor(1.0, 1.0);
  const auto now = planner.plan(
    contextWith({walking(Vec3(5.5, 0.2, 0), Vec3(-0.4, 0, 0))}), wide, 0);
  EXPECT_TRUE(planner.status().urgent);
  EXPECT_TRUE(now);
  // Time enough to make sure.
  planner.reset();
  EXPECT_FALSE(
    planner.plan(contextWith({walking(Vec3(9, 0.2, 0), Vec3(-0.4, 0, 0))}), wide, 0));
  EXPECT_FALSE(planner.status().urgent);
  // An agent that stands still does not run into the robot.
  planner.reset();
  EXPECT_FALSE(planner.plan(contextWith({standing(Vec3(3.2, 0.4, 0))}), wide, 0));
  EXPECT_FALSE(planner.status().urgent);
}

TEST_F(DetourPlannerTest, DoesNotWaitWhenAMovingAgentIsClose)
{
  // It would pass in front of the waiting robot, so staying is not urgent, only worth less.
  const Corridor wide = corridor(1.0, 1.0);
  const PlanningContext crossing = contextWith({walking(Vec3(3.2, 0.1, 0), Vec3(0, 0.08, 0))});
  EXPECT_TRUE(planner.plan(crossing, wide, 0));
  EXPECT_FALSE(planner.status().urgent);
  EXPECT_EQ(planner.status().cycles, 1);
  // One that stands there is not going anywhere, and one further away leaves time to make sure.
  planner.reset();
  EXPECT_FALSE(planner.plan(contextWith({standing(Vec3(3.2, 0.1, 0))}), wide, 0));
  EXPECT_EQ(planner.status().cycles, 1);
  planner.reset();
  EXPECT_FALSE(planner.plan(contextWith({walking(Vec3(8.5, 0, 0), Vec3(-0.3, 0, 0))}), wide, 0));
  EXPECT_EQ(planner.status().cycles, 1);
}

TEST_F(DetourPlannerTest, PassesCloselyRatherThanBeingRunInto)
{
  // Room to pass the agent without touching it, but not with the margin.
  const Corridor narrow = corridor(0.55, 0.55, 0.0, 0.0);
  const double contact = 0.1 + 0.3;
  const AgentContext agent = walking(Vec3(5.5, 0, 0), Vec3(-0.4, 0, 0));
  EXPECT_FALSE(planner.makeDetour(contextWith({agent}), narrow, VelocityPomdp::kLeft));
  const auto detour = planner.plan(contextWith({agent}), narrow, 0);
  ASSERT_TRUE(detour);
  EXPECT_TRUE(planner.status().urgent);
  EXPECT_TRUE(planner.status().tight);
  EXPECT_NEAR(detour->offset, contact + 2.0 * params.urgent_margin, 1e-9);
  EXPECT_GE(closestApproach(*detour, agent), contact + params.urgent_margin - 0.01);
  for (const double radius : detour->keep_out_radius) {
    EXPECT_LE(radius, contact + params.urgent_margin + 1e-9);
  }

  // With enough room it keeps the margin.
  planner.reset();
  const auto wide = planner.plan(contextWith({agent}), corridor(1.0, 1.0), 0);
  ASSERT_TRUE(wide);
  EXPECT_TRUE(planner.status().urgent);
  EXPECT_FALSE(planner.status().tight);
  EXPECT_NEAR(wide->offset, kRadius + params.clearance, 1e-9);
}

TEST_F(DetourPlannerTest, IsNotRefusedForACentimetreWhenThereIsNoTime)
{
  // The trajectory planner aims for radius + margin, and refuses what comes closer than the radius.
  const Corridor wide = corridor(1.0, 1.0);
  const double contact = 0.1 + 0.3;
  const auto close = planner.plan(
    contextWith({walking(Vec3(5.5, 0, 0), Vec3(-0.4, 0, 0))}), wide, 0);
  ASSERT_TRUE(close);
  ASSERT_FALSE(close->keep_out.empty());
  ASSERT_EQ(close->keep_out.size(), close->keep_out_radius.size());
  ASSERT_EQ(close->keep_out.size(), close->keep_out_until.size());
  const auto most = std::max_element(close->keep_out_radius.begin(), close->keep_out_radius.end());
  EXPECT_NEAR(*most, contact + params.urgent_margin, 1e-9);
  EXPECT_NEAR(*most + close->keep_out_margin, kRadius + params.clearance, 1e-9);
  // Nothing is left of the moments in which the agent is further away than that already.
  for (double x = 5.2; x < 5.8; x += 0.05) {
    planner.reset();
    const auto detour = planner.plan(
      contextWith({walking(Vec3(x, 0, 0), Vec3(-0.4, 0, 0))}), wide, 0);
    ASSERT_TRUE(detour);
    for (const double radius : detour->keep_out_radius) {
      EXPECT_GT(radius, 0.0);
    }
  }

  // With time for another try, or around one that stands still, the usual distance has to be kept.
  std::optional<Detour> usual;
  for (const AgentContext & agent :
    {walking(Vec3(9, 0, 0), Vec3(-0.4, 0, 0)), standing(Vec3(4, 0.2, 0))})
  {
    planner.reset();
    for (int k = 0; k < params.commit_cycles; ++k) {
      usual = planner.plan(contextWith({agent}), wide, 0);
    }
    ASSERT_TRUE(usual);
    EXPECT_NEAR(
      *std::max_element(usual->keep_out_radius.begin(), usual->keep_out_radius.end()), kRadius,
      1e-9);
    EXPECT_NEAR(usual->keep_out_margin, params.clearance, 1e-9);
  }
}

TEST_F(DetourPlannerTest, OffersOtherSidesInCaseTheBestIsRefused)
{
  const Corridor wide = corridor(1.0, 1.0);
  const PlanningContext ctx = contextWith({walking(Vec3(5.5, 0.2, 0), Vec3(-0.4, 0, 0))});
  const auto best = planner.plan(ctx, wide, 0);
  ASSERT_TRUE(best);
  ASSERT_TRUE(planner.status().urgent);
  const std::vector<Detour> others = planner.alternatives();
  ASSERT_GE(others.size(), 2u);
  for (const Detour & other : others) {
    EXPECT_GE(other.guide.size(), 2u);
    EXPECT_NEAR((other.guide.front() - best->guide.front()).norm(), 0.0, 1e-9);
    ASSERT_FALSE(other.keep_out.empty());
    // There is no time for another try, so none of them asks for more than has to be.
    EXPECT_LE(
      *std::max_element(other.keep_out_radius.begin(), other.keep_out_radius.end()),
      0.1 + 0.3 + params.urgent_margin + 1e-9);
  }
  EXPECT_NE(others.front().side, best->side);

  // The next one is what would be asked for after the refusal, a cycle later.
  DetourPlanner without(ModelParams(), params, 0.95, 42);
  const auto next = without.plan(ctx, wide, 1U << best->side);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->side, others.front().side);
  EXPECT_DOUBLE_EQ(next->offset, others.front().offset);
}

TEST_F(DetourPlannerTest, OffersToPassCloselyOnlyWhenItIsUrgent)
{
  const Corridor wide = corridor(1.0, 1.0);
  const auto times = [](const std::vector<Detour> & detours, int side) {
      return std::count_if(
        detours.begin(), detours.end(), [side](const Detour & d) {return d.side == side;});
    };
  // The best one keeps the usual distance, and there is a closer way on the same side.
  const auto urgent = planner.plan(
    contextWith({walking(Vec3(5.5, 0.2, 0), Vec3(-0.4, 0, 0))}), wide, 0);
  ASSERT_TRUE(urgent);
  EXPECT_FALSE(planner.status().tight);
  EXPECT_EQ(times(planner.alternatives(), urgent->side), 1);

  planner.reset();
  std::optional<Detour> usual;
  for (int k = 0; k < params.commit_cycles; ++k) {
    EXPECT_TRUE(planner.alternatives().empty() || k == 0);  // nothing asked for so far
    usual = planner.plan(contextWith({standing(Vec3(4, 0.2, 0))}), wide, 0);
  }
  ASSERT_TRUE(usual);
  EXPECT_FALSE(planner.alternatives().empty());
  EXPECT_EQ(times(planner.alternatives(), usual->side), 0);
  for (const Detour & other : planner.alternatives()) {
    EXPECT_EQ(times(planner.alternatives(), other.side), 1);
    EXPECT_NEAR(
      *std::max_element(other.keep_out_radius.begin(), other.keep_out_radius.end()), kRadius, 1e-9);
  }

  // Nothing is left of them once there is nothing to go around.
  EXPECT_FALSE(planner.plan(contextWith({}), wide, 0));
  EXPECT_TRUE(planner.alternatives().empty());
}

TEST_F(DetourPlannerTest, OffersOnlyWhatIsBetterThanStaying)
{
  // Room on one side only.
  const auto best = planner.plan(
    contextWith({walking(Vec3(5.5, 0, 0), Vec3(-0.4, 0, 0))}), corridor(1.0, 0.0, 0.0, 0.0), 0);
  ASSERT_TRUE(best);
  EXPECT_EQ(best->side, VelocityPomdp::kLeft);
  for (const Detour & other : planner.alternatives()) {
    EXPECT_EQ(other.side, VelocityPomdp::kLeft);
  }
}

TEST_F(DetourPlannerTest, PassesCloselyOnlyWhenItIsUrgent)
{
  const Corridor narrow = corridor(0.55, 0.55, 0.0, 0.0);
  // Still far away: there may be more room further on.
  EXPECT_EQ(
    sideFor(contextWith({walking(Vec3(9, 0, 0), Vec3(-0.4, 0, 0))}), narrow),
    VelocityPomdp::kCenter);
  EXPECT_TRUE(planner.status().blocked);
  EXPECT_FALSE(planner.status().urgent);
  // In front of one that stands still, or walks across, waiting is fine.
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(3.4, 0, 0))}), narrow), VelocityPomdp::kCenter);
  EXPECT_TRUE(planner.status().blocked);
  EXPECT_FALSE(planner.status().urgent);
  EXPECT_EQ(
    sideFor(contextWith({walking(Vec3(4, -1.5, 0), Vec3(0, 0.2, 0))}), narrow),
    VelocityPomdp::kCenter);
  EXPECT_FALSE(planner.status().urgent);
}

TEST_F(DetourPlannerTest, ANewDetourTakesThePlaceOfTheOldOne)
{
  // On a detour 0.8 m to the right, and the agent has come over to that side.
  PlanningContext ctx = contextWith({walking(Vec3(9, -0.6, 0), Vec3(-0.3, 0, 0))});
  std::vector<Vec3> points;
  Corridor c;
  c.start = 1.0;
  c.spacing = 0.25;
  const auto side = [](double x) {
      const auto ramp = [](double t) {return 0.5 * (1.0 - std::cos(M_PI * std::clamp(t, 0.0, 1.0)));};
      return -0.8 * std::min(ramp(x / 2.0), ramp((10.0 - x) / 2.0));
    };
  for (double x = 0.0; x <= 30.0; x += 0.1) {
    points.emplace_back(x, side(x), 0.0);
  }
  ctx.path = ReferencePath(points);
  for (int i = 0; i <= 44; ++i) {
    const double s = c.start + i * c.spacing;
    const double y = ctx.path.positionAt(s).y();
    c.bounds.push_back(Corridor::Bounds{1.0 - y, 1.0 + y, 0.5, 0.5});
    const ReferencePath::Frame frame = ctx.path.frameAt(s);
    c.nominal.push_back(Corridor::Offset{-y * frame.left.y(), 0.0});
  }
  const auto detour = planner.makeDetour(ctx, c, VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  // Counted from the path without detours: just enough to pass the agent.
  EXPECT_NEAR(detour->offset, kRadius + params.clearance - 0.6, 0.02);
  double highest = -1.0;
  for (const Vec3 & p : detour->guide) {
    highest = std::max(highest, p.y());
  }
  EXPECT_NEAR(highest, detour->offset, 0.05);
  EXPECT_NEAR(detour->guide.front().y(), ctx.path.positionAt(1.0).y(), 1e-9);
  EXPECT_NEAR(detour->guide.back().y(), 0.0, 0.06);
  EXPECT_GE(closestApproach(*detour, ctx.agents.front()), kRadius - 0.01);

  // Where the path does not come back in sight, the detour comes back to it.
  for (Corridor::Offset & offset : c.nominal) {
    offset.left = 0.8;
  }
  const auto to_path = planner.makeDetour(ctx, c, VelocityPomdp::kLeft);
  if (to_path) {
    const ReferencePath::Projection end = ctx.path.project(to_path->guide.back());
    EXPECT_LT(end.distance, 0.01);
  }
}

TEST_F(DetourPlannerTest, PassesOnTheShorterSide)
{
  const Corridor wide = corridor(1.0, 1.0);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(5, 0.3, 0))}), wide), VelocityPomdp::kRight);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(5, -0.3, 0))}), wide), VelocityPomdp::kLeft);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(5, 0, -0.45))}), wide), VelocityPomdp::kUp);
  EXPECT_EQ(sideFor(contextWith({standing(Vec3(5, 0, 0.45))}), wide), VelocityPomdp::kDown);
}

TEST_F(DetourPlannerTest, StaysInTheCorridor)
{
  const PlanningContext ctx = contextWith({standing(Vec3(5, 0, 0))});
  EXPECT_EQ(sideFor(ctx, corridor(0.5, 1.0)), VelocityPomdp::kRight);
  EXPECT_EQ(sideFor(ctx, corridor(1.0, 0.5)), VelocityPomdp::kLeft);
  EXPECT_EQ(sideFor(ctx, corridor(0.5, 0.5)), VelocityPomdp::kCenter);
  EXPECT_TRUE(planner.status().blocked);
  EXPECT_EQ(sideFor(ctx, Corridor()), VelocityPomdp::kCenter);

  // One narrow place on the way out is enough.
  Corridor pinched = corridor(1.0, 0.5);
  pinched.bounds[static_cast<std::size_t>(4.0 / pinched.spacing)].left = 0.1;
  EXPECT_EQ(sideFor(ctx, pinched), VelocityPomdp::kCenter);
}

TEST_F(DetourPlannerTest, ComesBackSoonerWhereTheCorridorNarrows)
{
  const PlanningContext ctx = contextWith({standing(Vec3(5, 0, 0))});
  const auto gentle = planner.makeDetour(ctx, corridor(1.0, 1.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(gentle);
  Corridor narrowing = corridor(1.0, 1.0);
  for (std::size_t i = 0; i < narrowing.bounds.size(); ++i) {
    if (narrowing.spacing * i > 5.7) {
      narrowing.bounds[i].left = 0.7;
    }
  }
  const auto sooner = planner.makeDetour(ctx, narrowing, VelocityPomdp::kLeft);
  ASSERT_TRUE(sooner);
  EXPECT_LT(sooner->guide.back().x(), gentle->guide.back().x());
  // Turning out is not cut short for that.
  EXPECT_NEAR(sooner->guide[10].y(), gentle->guide[10].y(), 0.02);
}

TEST_F(DetourPlannerTest, LeavesOutClosedSides)
{
  const PlanningContext ctx = contextWith({standing(Vec3(5, 0.3, 0))});
  const Corridor wide = corridor(1.2, 1.2, 0.0, 0.0);  // only to the left and right
  EXPECT_EQ(sideFor(ctx, wide), VelocityPomdp::kRight);
  EXPECT_EQ(sideFor(ctx, wide, 1U << VelocityPomdp::kRight), VelocityPomdp::kLeft);
  EXPECT_EQ(sideFor(ctx, wide, 0x1FEU), VelocityPomdp::kCenter);
}

TEST_F(DetourPlannerTest, AsksAfterSomeCyclesInARow)
{
  const Corridor wide = corridor(1.0, 1.0);
  const PlanningContext blocked = contextWith({standing(Vec3(5, 0, 0))});
  EXPECT_FALSE(planner.plan(blocked, wide, 0));
  EXPECT_FALSE(planner.plan(blocked, wide, 0));
  // The agent is gone for a cycle: start over.
  EXPECT_FALSE(planner.plan(contextWith({}), wide, 0));
  EXPECT_FALSE(planner.plan(blocked, wide, 0));
  EXPECT_FALSE(planner.plan(blocked, wide, 0));
  const auto first = planner.plan(blocked, wide, 0);
  ASSERT_TRUE(first);
  // And keeps asking, for the same side, although both are equally good.
  for (int k = 0; k < 10; ++k) {
    const auto again = planner.plan(blocked, wide, 0);
    ASSERT_TRUE(again);
    EXPECT_EQ(again->side, first->side);
  }
}

TEST_F(DetourPlannerTest, GuideGoesAroundAndComesBack)
{
  const PlanningContext ctx = contextWith({standing(Vec3(5, 0, 0))});
  const auto detour = planner.makeDetour(ctx, corridor(1.0, 1.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  EXPECT_NEAR(detour->offset, kRadius + params.clearance, 1e-9);
  EXPECT_NEAR((detour->guide.front() - Vec3(1, 0, 0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR(detour->guide.back().y(), 0.0, 1e-9);
  EXPECT_GT(detour->guide.back().x(), 7.0);
  ASSERT_EQ(detour->keep_out.size(), 1u);
  EXPECT_NEAR(detour->keep_out_radius[0], kRadius, 1e-9);
  double closest = std::numeric_limits<double>::infinity();
  for (const Vec3 & p : detour->guide) {
    closest = std::min(closest, (p - Vec3(5, 0, 0)).norm());
    EXPECT_GE(p.y(), -1e-9);
  }
  EXPECT_GE(closest, kRadius);
}

TEST_F(DetourPlannerTest, PassesAgentsBesideThePathToo)
{
  // Moving 0.85 m to the left would run into the second one; around both takes more room.
  const PlanningContext ctx =
    contextWith({standing(Vec3(5, 0, 0)), standing(Vec3(5.3, 1.2, 0))});
  EXPECT_FALSE(planner.makeDetour(ctx, corridor(1.0, 1.0), VelocityPomdp::kLeft));
  const auto wide = planner.makeDetour(ctx, corridor(3.0, 3.0), VelocityPomdp::kLeft);
  ASSERT_TRUE(wide);
  EXPECT_NEAR(wide->offset, 1.2 + kRadius + params.clearance, 1e-9);
  EXPECT_EQ(wide->keep_out.size(), 2u);
  EXPECT_EQ(sideFor(ctx, corridor(1.0, 1.0)), VelocityPomdp::kRight);
}

TEST_F(DetourPlannerTest, OneDetourForAgentsCloseBehindEachOther)
{
  // The second is beyond the lookahead, but a detour around the first would end in front of it.
  const auto both = planner.makeDetour(
    contextWith({standing(Vec3(4.5, 0, 0)), standing(Vec3(7, 0, 0))}), corridor(1.0, 1.0),
    VelocityPomdp::kLeft);
  ASSERT_TRUE(both);
  EXPECT_EQ(both->keep_out.size(), 2u);
  for (const Vec3 & p : both->guide) {
    EXPECT_GE((p - Vec3(4.5, 0, 0)).norm(), kRadius);
    EXPECT_GE((p - Vec3(7, 0, 0)).norm(), kRadius);
  }

  // Far enough apart, the second is for later. Its sphere is on the path the detour rejoins.
  const auto first = planner.makeDetour(
    contextWith({standing(Vec3(4, 0, 0)), standing(Vec3(9.5, 0, 0))}), corridor(1.0, 1.0),
    VelocityPomdp::kLeft);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->keep_out.size(), 1u);
}

TEST_F(DetourPlannerTest, KeepsClearOfAgentsThePathAlreadyPasses)
{
  const auto detour = planner.makeDetour(
    contextWith({standing(Vec3(3.5, -0.85, 0)), standing(Vec3(5.5, 0, 0))}), corridor(1.0, 1.0),
    VelocityPomdp::kLeft);
  ASSERT_TRUE(detour);
  EXPECT_EQ(detour->keep_out.size(), 2u);
}

TEST_F(DetourPlannerTest, NeedsDistanceToTurnAndToComeBack)
{
  const Corridor wide = corridor(1.0, 1.0);
  EXPECT_FALSE(
    planner.makeDetour(contextWith({standing(Vec3(1.9, 0, 0))}), wide, VelocityPomdp::kLeft));
  const auto near_the_end = [&](double rest) {
      return planner.makeDetour(
        contextWith({standing(Vec3(5, 0, 0))}, 5.0 + rest), wide, VelocityPomdp::kLeft);
    };
  EXPECT_FALSE(near_the_end(0.9));
  const auto tight = near_the_end(1.5);
  ASSERT_TRUE(tight);
  EXPECT_NEAR((tight->guide.back() - Vec3(6.5, 0, 0)).norm(), 0.0, 1e-9);
}

TEST_F(DetourPlannerTest, WaitsForAnAgentThatMayStepAside)
{
  // It stands still, but is expected to walk off to the left: pass on the right.
  // Close enough for the wait to cost more than the way around.
  const double x = 4.0;
  AgentContext agent = standing(Vec3(x, 0, 0));
  agent.observation.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(x, 0, 0), Vec3(x, 6, 0)});
  agent.observation.path_confidences = {1.0};
  agent.intentions = IntentionTracker::intentionsOf(agent.observation);
  agent.probabilities = IntentionTracker(ModelParams(), BeliefParams()).prior(agent.observation);
  EXPECT_EQ(sideFor(contextWith({agent}), corridor(1.0, 1.0)), VelocityPomdp::kRight);
}

TEST(Corridor, InterpolatesConservatively)
{
  Corridor c;
  EXPECT_FALSE(c.fits(1.0, 0.1, 0.0));
  EXPECT_TRUE(c.fits(1.0, 0.0, 0.0));
  c.start = 2.0;
  c.spacing = 0.5;
  c.bounds = {{1.0, 0.4, 0.3, 0.2}, {0.6, 0.8, 0.3, 0.2}};
  EXPECT_DOUBLE_EQ(c.at(2.2).left, 0.6);
  EXPECT_DOUBLE_EQ(c.at(2.2).right, 0.4);
  EXPECT_DOUBLE_EQ(c.at(0.0).left, 1.0);
  EXPECT_DOUBLE_EQ(c.at(9.0).right, 0.8);
  EXPECT_TRUE(c.fits(9.0, -0.8, 0.3));
  EXPECT_FALSE(c.fits(9.0, 0.7, 0.0));
  EXPECT_FALSE(c.fits(9.0, 0.0, -0.25));
}

TEST(Corridor, KnowsWhereTheNominalPathIs)
{
  Corridor c;
  EXPECT_DOUBLE_EQ(c.nominalAt(3.0).left, 0.0);
  EXPECT_DOUBLE_EQ(c.end(), 0.0);
  c.start = 2.0;
  c.spacing = 0.5;
  c.bounds.resize(3);
  c.nominal = {{0.0, 0.0}, {0.4, -0.2}, {0.8, -0.2}};
  EXPECT_DOUBLE_EQ(c.end(), 3.0);
  EXPECT_DOUBLE_EQ(c.nominalAt(1.0).left, 0.0);
  EXPECT_NEAR(c.nominalAt(2.25).left, 0.2, 1e-12);
  EXPECT_NEAR(c.nominalAt(2.25).up, -0.1, 1e-12);
  EXPECT_DOUBLE_EQ(c.nominalAt(9.0).left, 0.8);
}

TEST(Corridor, IsLimitedFromTheNominalPath)
{
  // Going around to the left, 0.9 m from it: the way back, and past it to the other side, is free.
  Corridor c;
  c.spacing = 1.0;
  c.bounds.assign(3, Corridor::Bounds{0.4, 1.9, 0.7, 0.2});
  c.nominal = {Corridor::Offset{-0.9, 0.1}, Corridor::Offset{-1.2, 0.0}};
  c.limitTo(1.0, 0.5);
  EXPECT_NEAR(c.bounds[0].left, 0.1, 1e-9);
  EXPECT_NEAR(c.bounds[0].right, 1.9, 1e-9);
  EXPECT_NEAR(c.bounds[0].up, 0.6, 1e-9);
  EXPECT_NEAR(c.bounds[0].down, 0.2, 1e-9);
  // Further out than allowed: only back.
  EXPECT_DOUBLE_EQ(c.bounds[1].left, 0.0);
  EXPECT_NEAR(c.bounds[1].right, 1.9, 1e-9);
  // Without a nominal path, from the path itself.
  EXPECT_NEAR(c.bounds[2].left, 0.4, 1e-9);
  EXPECT_NEAR(c.bounds[2].right, 1.0, 1e-9);
  EXPECT_NEAR(c.bounds[2].up, 0.5, 1e-9);
}
