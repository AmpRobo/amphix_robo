// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/keep_out.hpp>

#include <gtest/gtest.h>

using amphix::KeepOut;
using amphix::stillKeptOut;
using Vec3 = Eigen::Vector3d;

namespace
{

const Vec3 kForward(0.4, 0.0, 0.0);

KeepOut at(double x, double until = 0.0)
{
  return KeepOut{Vec3(x, 0.0, 0.0), 0.75, 0.1, until};
}

}  // namespace

TEST(KeepOut, OfAStandingAgentHoldsUntilPassed)
{
  EXPECT_TRUE(stillKeptOut(at(5.0), Vec3::Zero(), kForward, 1.0e9));
  EXPECT_TRUE(stillKeptOut(at(5.0), Vec3(5.7, 0.0, 0.0), kForward, 1.0e9));
  EXPECT_FALSE(stillKeptOut(at(5.0), Vec3(5.8, 0.0, 0.0), kForward, 1.0e9));
}

TEST(KeepOut, OfAMovingAgentEndsWhenItHasLeft)
{
  // Also when the robot was held back and has not got there yet.
  EXPECT_TRUE(stillKeptOut(at(5.0, 100.0), Vec3::Zero(), kForward, 99.0));
  EXPECT_FALSE(stillKeptOut(at(5.0, 100.0), Vec3::Zero(), kForward, 101.0));
  EXPECT_FALSE(stillKeptOut(at(5.0, 100.0), Vec3(6.0, 0.0, 0.0), kForward, 99.0));
}

TEST(KeepOut, IsNotPassedByARobotThatStands)
{
  EXPECT_TRUE(stillKeptOut(at(-5.0), Vec3::Zero(), Vec3::Zero(), 1.0));
  EXPECT_FALSE(stillKeptOut(at(-5.0, 1.0), Vec3::Zero(), Vec3::Zero(), 2.0));
}
