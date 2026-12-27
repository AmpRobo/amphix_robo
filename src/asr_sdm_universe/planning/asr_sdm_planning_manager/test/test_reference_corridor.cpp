// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/reference_corridor.hpp>

#include <gtest/gtest.h>

#include <algorithm>

using amphix::corridorAt;
using amphix::CorridorLimits;
using amphix::CorridorSample;
using amphix::ReferenceLine;
using Vec3 = Eigen::Vector3d;

namespace
{

const ReferenceLine kStraight({Vec3(0, 0, 0), Vec3(10, 0, 0)});

bool everywhere(const Vec3 &) { return true; }
double noObstacle(const Vec3 &) { return 1.0e4; }

}  // namespace

TEST(ReferenceLine, FrameAndProjection)
{
  const ReferenceLine line({Vec3(0, 0, 0), Vec3(0, 2, 0), Vec3(0, 2, 0), Vec3(0, 2, 3)});
  EXPECT_DOUBLE_EQ(line.length(), 5.0);
  EXPECT_NEAR((line.frameAt(1.0).left - Vec3(-1, 0, 0)).norm(), 0.0, 1e-12);
  EXPECT_NEAR((line.frameAt(1.0).up - Vec3(0, 0, 1)).norm(), 0.0, 1e-12);
  // Straight up: world +y counts as left, as in the behavior planner.
  EXPECT_NEAR((line.frameAt(4.0).left - Vec3(0, 1, 0)).norm(), 0.0, 1e-12);
  EXPECT_NEAR(line.project(Vec3(1, 1.5, 0)).s, 1.5, 1e-12);
  EXPECT_NEAR((line.positionAt(9.0) - Vec3(0, 2, 3)).norm(), 0.0, 1e-12);
  EXPECT_FALSE(ReferenceLine({Vec3(1, 1, 1), Vec3(1, 1, 1)}).valid());
}

TEST(Corridor, FreeSpaceUpToTheLimits)
{
  const CorridorLimits limits;
  const CorridorSample c = corridorAt(kStraight, kStraight, 5.0, limits, noObstacle, everywhere);
  EXPECT_DOUBLE_EQ(c.left, limits.half_width);
  EXPECT_DOUBLE_EQ(c.right, limits.half_width);
  EXPECT_DOUBLE_EQ(c.up, limits.half_height);
  EXPECT_DOUBLE_EQ(c.down, limits.half_height);
}

TEST(Corridor, EndsInFrontOfObstaclesAndTheUnknown)
{
  const CorridorLimits limits;
  const auto wall = [](const Vec3 & p) { return std::max(0.0, 0.8 - p.y()); };
  const auto known = [](const Vec3 & p) { return p.y() > -0.45; };
  const CorridorSample c = corridorAt(kStraight, kStraight, 5.0, limits, wall, known);
  EXPECT_NEAR(c.left, 0.5, 1e-9);  // 0.3 m from the wall
  EXPECT_NEAR(c.right, 0.4, 1e-9);
}

TEST(Corridor, MayMoveAwayFromAnObstacleThePathPassesClosely)
{
  const CorridorLimits limits;
  const auto wall = [](const Vec3 & p) { return std::max(0.0, 0.2 - p.y()); };
  const CorridorSample c = corridorAt(kStraight, kStraight, 5.0, limits, wall, everywhere);
  EXPECT_DOUBLE_EQ(c.left, 0.0);
  EXPECT_DOUBLE_EQ(c.right, limits.half_width);
}

TEST(Corridor, IsMeasuredFromTheNominalPath)
{
  // Already 0.6 m to the left of it on a detour.
  const ReferenceLine detour({Vec3(0, 0.6, 0), Vec3(10, 0.6, 0)});
  const CorridorLimits limits;
  const CorridorSample c = corridorAt(detour, kStraight, 5.0, limits, noObstacle, everywhere);
  EXPECT_NEAR(c.left, 0.4, 1e-9);
  EXPECT_NEAR(c.right, 1.6, 1e-9);
  EXPECT_NEAR(c.nominal_left, -0.6, 1e-9);
  EXPECT_NEAR(c.nominal_up, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(
    corridorAt(kStraight, kStraight, 5.0, limits, noObstacle, everywhere).nominal_left, 0.0);
  // Further out than allowed: only back.
  const ReferenceLine far({Vec3(0, 1.3, 0), Vec3(10, 1.3, 0)});
  EXPECT_DOUBLE_EQ(corridorAt(far, kStraight, 5.0, limits, noObstacle, everywhere).left, 0.0);
}
