#include <gtest/gtest.h>

#include <cmath>

#include "amphix_behavior_planner/reference_path.hpp"

namespace avp = amphix::velocity_planner;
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
