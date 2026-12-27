#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "amphix_behavior_planner/reference_path.hpp"

namespace avp = amphix::behavior_planner;
using avp::ReferencePath;
using avp::Vec3;

namespace
{

ReferencePath lShape()
{
  // 1 m along +x, then 2 m along +y.
  return ReferencePath({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 2, 0)});
}

void expectNear(const Vec3 & a, const Vec3 & b)
{
  EXPECT_NEAR((a - b).norm(), 0.0, 1e-9) << a.transpose() << " vs " << b.transpose();
}

}  // namespace

TEST(ReferencePath, LengthAndPosition)
{
  const ReferencePath path = lShape();
  EXPECT_DOUBLE_EQ(path.length(), 3.0);
  expectNear(path.positionAt(0.5), Vec3(0.5, 0, 0));
  expectNear(path.positionAt(1.0), Vec3(1, 0, 0));
  expectNear(path.positionAt(2.0), Vec3(1, 1, 0));
  expectNear(path.positionAt(3.0), Vec3(1, 2, 0));
}

TEST(ReferencePath, ExtendsEndSegments)
{
  const ReferencePath path = lShape();
  expectNear(path.positionAt(-1.0), Vec3(-1, 0, 0));
  expectNear(path.positionAt(4.0), Vec3(1, 3, 0));
  expectNear(path.tangentAt(-1.0), Vec3(1, 0, 0));
  expectNear(path.tangentAt(10.0), Vec3(0, 1, 0));
}

TEST(ReferencePath, SpeedLimitFromTimes)
{
  EXPECT_TRUE(std::isinf(lShape().speedLimitAt(0.5)));

  // 1 m in 5 s, 1 m in 2.5 s; the third point is a copy and changes nothing.
  const ReferencePath path(
    {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, {3.0, 8.0, 8.0, 10.5});
  EXPECT_EQ(path.size(), 3u);
  EXPECT_NEAR(path.speedLimitAt(0.0), 0.2, 1e-12);
  EXPECT_NEAR(path.speedLimitAt(0.9), 0.2, 1e-12);
  EXPECT_NEAR(path.speedLimitAt(1.1), 0.4, 1e-12);
  EXPECT_NEAR(path.speedLimitAt(-1.0), 0.2, 1e-12);
  EXPECT_NEAR(path.speedLimitAt(5.0), 0.4, 1e-12);

  // No time passes: no limit. A time per point is needed.
  EXPECT_TRUE(
    std::isinf(ReferencePath({Vec3(0, 0, 0), Vec3(1, 0, 0)}, {1.0, 1.0}).speedLimitAt(0.5)));
  EXPECT_THROW(ReferencePath({Vec3(0, 0, 0), Vec3(1, 0, 0)}, {1.0}), std::invalid_argument);
}

TEST(ReferencePath, HistoryBeforeTheStart)
{
  // Came along +y, then the path turns off along +x.
  ReferencePath path({Vec3(0, 0, 0), Vec3(2, 0, 0)});
  path.setHistory({Vec3(0, 0, 0), Vec3(0, -0.5, 0), Vec3(0, -1, 0)});
  expectNear(path.positionAt(-0.3), Vec3(0, -0.3, 0));
  expectNear(path.positionAt(-0.8), Vec3(0, -0.8, 0));
  expectNear(path.tangentAt(-0.3), Vec3(0, 1, 0));
  // Past the oldest point it goes on straight.
  expectNear(path.positionAt(-1.7), Vec3(0, -1.7, 0));

  // The path itself is the same.
  EXPECT_DOUBLE_EQ(path.length(), 2.0);
  EXPECT_EQ(path.size(), 2u);
  expectNear(path.positionAt(0.0), Vec3(0, 0, 0));
  expectNear(path.positionAt(0.5), Vec3(0.5, 0, 0));
  expectNear(path.tangentAt(0.0), Vec3(1, 0, 0));
  EXPECT_NEAR(path.project(Vec3(0, -0.8, 0)).s, 0.0, 1e-9);

  // A history that starts a bit before the path is joined to it; an empty one is none.
  path.setHistory({Vec3(0, -0.2, 0), Vec3(-1, -0.2, 0)});
  expectNear(path.positionAt(-0.1), Vec3(0, -0.1, 0));
  expectNear(path.positionAt(-0.7), Vec3(-0.5, -0.2, 0));
  path.setHistory({});
  expectNear(path.positionAt(-0.5), Vec3(-0.5, 0, 0));
}

TEST(ReferencePath, Projection)
{
  const ReferencePath path = lShape();
  const auto p = path.project(Vec3(0.5, 0.3, 0));
  EXPECT_NEAR(p.s, 0.5, 1e-9);
  EXPECT_NEAR(p.distance, 0.3, 1e-9);

  const auto q = path.project(Vec3(1.5, 1.5, 1.0));
  EXPECT_NEAR(q.s, 2.5, 1e-9);
  EXPECT_NEAR(q.distance, std::hypot(0.5, 1.0), 1e-9);

  // Beyond the end: clamped to the last point.
  const auto r = path.project(Vec3(1, 5, 0));
  EXPECT_NEAR(r.s, 3.0, 1e-9);
  EXPECT_NEAR(r.distance, 3.0, 1e-9);
}

TEST(ReferencePath, WindowedProjection)
{
  // Out and back along x: the same point is on both legs.
  const ReferencePath path({Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 0.1, 0), Vec3(0, 0.1, 0)});
  const Vec3 p(1.0, 0.04, 0.0);
  EXPECT_NEAR(path.project(p).s, 1.0, 1e-9);
  EXPECT_NEAR(path.project(p, 2.1, 4.1).s, 3.1, 1e-9);
}

TEST(ReferencePath, MergesDuplicatesAndHandlesDegenerate)
{
  const ReferencePath path({Vec3(0, 0, 0), Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 0, 0)});
  EXPECT_EQ(path.size(), 2u);
  EXPECT_DOUBLE_EQ(path.length(), 1.0);

  const ReferencePath single({Vec3(1, 2, 3)});
  EXPECT_EQ(single.size(), 1u);
  EXPECT_DOUBLE_EQ(single.length(), 0.0);
  expectNear(single.positionAt(5.0), Vec3(1, 2, 3));
  expectNear(single.tangentAt(0.0), Vec3::Zero());

  const ReferencePath empty;
  EXPECT_TRUE(empty.empty());
  EXPECT_DOUBLE_EQ(empty.length(), 0.0);
}

TEST(ReferencePath, FrameAndOffsetPoint)
{
  // Along +x: left is +y, up is +z.
  const ReferencePath path = lShape();
  ReferencePath::Frame f = path.frameAt(0.5);
  expectNear(f.tangent, Vec3(1, 0, 0));
  expectNear(f.left, Vec3(0, 1, 0));
  expectNear(f.up, Vec3(0, 0, 1));
  expectNear(path.offsetPoint(0.5, 0.2, -0.1), Vec3(0.5, 0.2, -0.1));

  // Along +y: left is -x.
  f = path.frameAt(2.0);
  expectNear(f.left, Vec3(-1, 0, 0));
  expectNear(f.up, Vec3(0, 0, 1));
  expectNear(path.offsetPoint(2.0, 0.3, 0.0), Vec3(0.7, 1, 0));

  // Climbing at 45 degrees: up tilts back against the tangent and stays orthogonal.
  const ReferencePath ramp({Vec3(0, 0, 0), Vec3(1, 0, 1)});
  f = ramp.frameAt(0.5);
  expectNear(f.left, Vec3(0, 1, 0));
  expectNear(f.up, Vec3(-1, 0, 1) / std::sqrt(2.0));

  // Vertical: world +y is the left.
  const ReferencePath shaft({Vec3(0, 0, 0), Vec3(0, 0, 2)});
  f = shaft.frameAt(1.0);
  expectNear(f.left, Vec3(0, 1, 0));
  expectNear(f.up, Vec3(-1, 0, 0));

  // No segment: world axes.
  f = ReferencePath({Vec3(1, 2, 3)}).frameAt(0.0);
  expectNear(f.tangent, Vec3(1, 0, 0));
  expectNear(f.left, Vec3(0, 1, 0));
}
