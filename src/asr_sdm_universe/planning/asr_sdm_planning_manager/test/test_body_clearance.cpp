// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/body_clearance.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using amphix::BodyConflict;
using amphix::bodyConflicts;
using amphix::KeepOut;
using amphix::pushAway;
using amphix::body_model::BodyModel;
using amphix::body_model::JointAngles;
using amphix::body_model::PredictedBody;
using Vec3 = Eigen::Vector3d;

namespace
{

constexpr double kSpacing = 0.05;
constexpr double kClearance = 0.05;

bool everywhere(const Vec3 &) { return true; }

// Vertical pole.
amphix::MapDistance pole(double x, double y, double radius)
{
  return [=](const Vec3 & p) { return std::hypot(p.x() - x, p.y() - y) - radius; };
}

// 2 m straight on along +x, a quarter turn to the left, straight on.
std::vector<Vec3> turn(double radius)
{
  std::vector<Vec3> way;
  const double arc = radius * M_PI / 2.0;
  for (double s = 0.0; s < 2.0 + arc + 2.0; s += kSpacing) {
    if (s < 2.0) {
      way.emplace_back(s, 0.0, 0.0);
    } else if (s < 2.0 + arc) {
      const double a = (s - 2.0) / radius;
      way.emplace_back(2.0 + radius * std::sin(a), radius * (1.0 - std::cos(a)), 0.0);
    } else {
      way.emplace_back(2.0 + radius, radius + s - 2.0 - arc, 0.0);
    }
  }
  return way;
}

PredictedBody follow(
  const std::vector<Vec3> & way, const JointAngles & angles = JointAngles(6, 0.0))
{
  return BodyModel().predict(way, 0.0, kSpacing, way[1] - way[0], angles);
}

double closest(const std::vector<Vec3> & way, const amphix::MapDistance & distance)
{
  double d = 1.0e9;
  for (const Vec3 & p : way) d = std::min(d, distance(p));
  return d;
}

}  // namespace

TEST(BodyClearance, FreeWhereNothingStands)
{
  const PredictedBody body = follow(turn(0.7));
  EXPECT_TRUE(bodyConflicts(body, kClearance, 10.0, pole(0.0, 3.0, 0.1), everywhere).empty());
}

// The head passes the pole on the outside of a turn with room to spare. The tail
// swings out towards it.
TEST(BodyClearance, SeesTheTailSwingOut)
{
  const std::vector<Vec3> way = turn(0.7);
  // Centre of the turn: (2, 0.7). 0.6 rad into it, 0.12 m outside the way.
  const double r = 0.7 + 0.12 + 0.1;
  const auto distance = pole(2.0 + r * std::sin(0.6), 0.7 - r * std::cos(0.6), 0.1);
  EXPECT_GT(closest(way, distance), 0.1);
  const PredictedBody body = follow(way);
  const std::vector<BodyConflict> conflicts =
    bodyConflicts(body, kClearance, 10.0, distance, everywhere);
  ASSERT_EQ(conflicts.size(), 1U);
  EXPECT_LT(conflicts[0].distance, kClearance);
  EXPECT_NEAR(conflicts[0].distance, distance(conflicts[0].point), 1.0e-9);
  // After the head has gone by, which is at 2.42 m.
  EXPECT_GT(conflicts[0].travel, 2.8);
  EXPECT_LT(conflicts[0].travel, 4.0);
  // Not as far as that.
  EXPECT_TRUE(bodyConflicts(body, kClearance, 2.0, distance, everywhere).empty());
  // Nothing is known there.
  EXPECT_TRUE(
    bodyConflicts(body, kClearance, 10.0, distance, [](const Vec3 & p) { return p.x() < 1.0; })
      .empty());
}

TEST(BodyClearance, OneConflictPerObstacle)
{
  const std::vector<Vec3> way = turn(5.0);
  const auto first = pole(1.0, 0.1, 0.08);
  const auto second = pole(1.0, -4.0, 0.08);
  const auto third = pole(3.9, 0.3, 0.1);
  const auto distance = [=](const Vec3 & p) {
    return std::min({first(p), second(p), third(p)});
  };
  const std::vector<BodyConflict> conflicts =
    bodyConflicts(follow(way), kClearance, 10.0, distance, everywhere);
  ASSERT_EQ(conflicts.size(), 2U);
  EXPECT_LT(conflicts[0].travel, conflicts[1].travel);
  EXPECT_LT((conflicts[0].point - Vec3(1.0, 0.0, 0.0)).norm(), 0.15);
}

// The body gets too close first and touches later: a stop has to go by the latter.
TEST(BodyClearance, TellsWhenItGetsThatClose)
{
  // Bending slowly towards a wall.
  const std::vector<Vec3> way = turn(5.0);
  const auto wall = [](const Vec3 & p) { return 0.5 - p.y(); };
  const PredictedBody body = follow(way);
  const auto close = bodyConflicts(body, 0.2, 10.0, wall, everywhere);
  const auto contact = bodyConflicts(body, -0.05, 10.0, wall, everywhere);
  ASSERT_EQ(close.size(), 1U);
  ASSERT_EQ(contact.size(), 1U);
  EXPECT_GT(contact[0].travel, close[0].travel + 0.3);
  EXPECT_DOUBLE_EQ(amphix::closestOf(close), close[0].distance);
  EXPECT_TRUE(std::isinf(amphix::closestOf({})));
}

// A robot that already lies against something has to be able to drive away.
TEST(BodyClearance, ABodyThatIsTooCloseAlreadyMayLeave)
{
  const PredictedBody body = follow(turn(5.0));
  const auto beside = pole(-0.5, 0.12, 0.1);
  EXPECT_LT(beside(Vec3(-0.5, 0.0, 0.0)), kClearance);
  EXPECT_TRUE(bodyConflicts(body, kClearance, 10.0, beside, everywhere).empty());
  // But not press against it.
  const PredictedBody bent = follow(turn(5.0), {0.0, 0.0, 0.3, 0.0, 0.0, 0.0});
  const Vec3 tail = bent.pointAt(0.0, bent.length());
  const auto in_the_way = pole(tail.x() + 0.3, 0.0, 0.05);
  EXPECT_FALSE(bodyConflicts(bent, kClearance, 10.0, in_the_way, everywhere).empty());
}

// The way has to leave the sphere by moving away from the obstacle.
TEST(BodyClearance, PushesTheWayOffTheObstacle)
{
  const std::vector<Vec3> way = turn(5.0);
  const auto distance = pole(1.0, 0.2, 0.1);
  BodyConflict conflict;
  conflict.point = Vec3(1.0, 0.07, 0.0);
  conflict.distance = distance(conflict.point);
  const KeepOut sphere = pushAway(conflict, way, 0.06, 0.3, distance);
  const Vec3 beside(1.0, 0.0, 0.0);
  EXPECT_NEAR((beside - sphere.center).norm(), sphere.radius - 0.06, 1.0e-6);
  EXPECT_GT(sphere.center.y(), 0.5);  // on the side of the obstacle
  // The way is 0.1 m from the pole, 0.2 m short of what the optimizer wants. The
  // sphere asks for those and the shift, so that it is what counts there.
  EXPECT_NEAR(sphere.margin, 0.2, 0.01);
  const double to_sphere = (beside - sphere.center).norm() - sphere.radius - sphere.margin + 0.3;
  EXPECT_NEAR(to_sphere, distance(beside) - 0.06, 0.01);
  // Far from it, only the shift is asked for.
  EXPECT_DOUBLE_EQ(pushAway(conflict, way, 0.06, 0.05, distance).margin, 0.0);
  EXPECT_NEAR((beside + Vec3(0.0, -0.06, 0.0) - sphere.center).norm(), sphere.radius, 1.0e-3);
}

TEST(BodyClearance, PushesBackToTheWayBetweenObstacles)
{
  const std::vector<Vec3> way = turn(5.0);
  BodyConflict conflict;
  conflict.point = Vec3(1.0, 0.1, 0.0);
  const auto flat = [](const Vec3 &) { return 0.02; };
  const KeepOut sphere = pushAway(conflict, way, 0.05, 0.3, flat);
  EXPECT_GT(sphere.center.y(), 0.5);  // the way moves on to the other side of the body
  conflict.point = way[20];
  EXPECT_TRUE(pushAway(conflict, way, 0.05, 0.3, flat).center.allFinite());
}
