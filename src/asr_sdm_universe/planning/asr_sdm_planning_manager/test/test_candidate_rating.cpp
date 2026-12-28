// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/candidate_rating.hpp>

#include <gtest/gtest.h>

using amphix::bestCandidate;
using amphix::CandidateProblem;
using amphix::CandidateRating;

namespace
{

// hermite.w_time and hermite.w_smooth
constexpr double kTime = 1.0;
constexpr double kSmooth = 10.0;

CandidateRating rated(
  double duration, double jerk, double ratio = 1.0,
  CandidateProblem problem = CandidateProblem::None)
{
  return CandidateRating{problem, duration, jerk, ratio};
}

std::size_t best(const std::vector<CandidateRating> & candidates)
{
  return bestCandidate(candidates, kTime, kSmooth);
}

}  // namespace

TEST(CandidateRating, ALoopIsNotPreferredForBeingSlow)
{
  // Replans on the way back from a detour, as recorded (random forest, seed 4):
  // the direct way of 7 m, and one that swings out and loops back to the goal.
  EXPECT_EQ(best({rated(18.93, 0.05557), rated(61.09, 0.04261, 1.013)}), 0u);
  EXPECT_EQ(best({rated(18.97, 0.06062), rated(53.26, 0.04147, 1.015)}), 0u);
  EXPECT_EQ(best({rated(53.26, 0.04147, 1.015), rated(18.97, 0.06062)}), 1u);
}

TEST(CandidateRating, DrivingTheSameWaySlowerIsNoBetter)
{
  // Half the speed: 1/32 of the jerk.
  EXPECT_EQ(best({rated(20.0, 0.5), rated(40.0, 0.5 / 32.0)}), 0u);
}

TEST(CandidateRating, OfEquallyLongOnesTheSmootherIsPreferred)
{
  EXPECT_EQ(best({rated(20.0, 0.5), rated(20.0, 0.1)}), 1u);
}

TEST(CandidateRating, ACornerThatTurnsTooFastCosts)
{
  EXPECT_EQ(best({rated(18.0, 0.1, 1.5), rated(20.0, 0.1)}), 1u);
}

TEST(CandidateRating, AProblemOutweighsAnyCost)
{
  const CandidateRating slow = rated(60.0, 1.0, 1.5);
  const CandidateRating agent = rated(20.0, 0.1, 1.0, CandidateProblem::TooCloseToAgent);
  const CandidateRating body = rated(19.0, 0.1, 1.0, CandidateProblem::BodyTooCloseToMap);
  const CandidateRating map = rated(18.0, 0.1, 1.0, CandidateProblem::CollidesWithMap);
  EXPECT_EQ(best({map, body, agent, slow}), 3u);
  EXPECT_EQ(best({map, body, agent}), 2u);
  EXPECT_EQ(best({map, body}), 1u);
  EXPECT_EQ(best({map}), 0u);
}
