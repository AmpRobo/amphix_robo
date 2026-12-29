// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/detour_check.hpp>

#include <gtest/gtest.h>

using amphix::DetourLimits;
using amphix::DetourMeasures;
using amphix::detourProblem;

namespace
{

DetourMeasures measured(
  double keep_out_clearance, double heading_rate_ratio, double length, double guide_length)
{
  DetourMeasures m;
  m.keep_out_clearance = keep_out_clearance;
  m.heading_rate_ratio = heading_rate_ratio;
  m.length = length;
  m.guide_length = guide_length;
  return m;
}

}  // namespace

TEST(DetourCheck, RefusesALoop)
{
  // Recorded in simulation, an agent turning toward the robot in front of it: clear of the agent
  // and the map and no faster turns than allowed, but 39 to 51 s instead of 23 to 24 s.
  const DetourLimits limits;
  EXPECT_NE(detourProblem(measured(0.07, 1.36, 12.95, 6.86), limits), "");
  EXPECT_NE(detourProblem(measured(0.12, 1.37, 13.99, 7.21), limits), "");
  EXPECT_NE(detourProblem(measured(0.13, 1.37, 10.95, 7.16), limits), "");
}

TEST(DetourCheck, TakesADetourThatSwingsOutALittle)
{
  const DetourLimits limits;
  EXPECT_EQ(detourProblem(measured(0.10, 1.00, 7.49, 7.50), limits), "");
  // The longest of the good ones, 27 s instead of 23 s.
  EXPECT_EQ(detourProblem(measured(0.16, 1.37, 8.85, 6.86), limits), "");
}

TEST(DetourCheck, ComparesWithTheLengthOfTheGuide)
{
  DetourLimits limits;
  limits.max_length_ratio = 1.4;
  EXPECT_EQ(detourProblem(measured(0.1, 1.0, 2.7, 2.0), limits), "");
  EXPECT_NE(detourProblem(measured(0.1, 1.0, 2.9, 2.0), limits), "");
  limits.max_length_ratio = 1.5;
  EXPECT_EQ(detourProblem(measured(0.1, 1.0, 2.9, 2.0), limits), "");
}

TEST(DetourCheck, NamesTheProblem)
{
  const DetourLimits limits;
  DetourMeasures m = measured(0.1, 1.0, 7.0, 7.0);
  EXPECT_EQ(detourProblem(m, limits), "");
  m.length = 10.0;
  EXPECT_NE(detourProblem(m, limits).find("long"), std::string::npos);
  m.heading_rate_ratio = 1.6;
  EXPECT_NE(detourProblem(m, limits).find("too fast"), std::string::npos);
  m.collides = true;
  EXPECT_NE(detourProblem(m, limits).find("map"), std::string::npos);
  m.keep_out_clearance = -0.01;
  EXPECT_NE(detourProblem(m, limits).find("agent"), std::string::npos);
}

TEST(DetourCheck, NeedsNoAgent)
{
  // Without an agent, as when it only makes room for the body.
  DetourMeasures m;
  m.length = 7.0;
  m.guide_length = 7.0;
  EXPECT_EQ(detourProblem(m, DetourLimits()), "");
}
