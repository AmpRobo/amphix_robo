#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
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
  // Walking: left to the speed.
  EXPECT_EQ(
    sideFor(contextWith({standing(Vec3(5, 0, 0), Vec3(0, 0.4, 0))}), wide),
    VelocityPomdp::kCenter);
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
  const double x = 4.5;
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
