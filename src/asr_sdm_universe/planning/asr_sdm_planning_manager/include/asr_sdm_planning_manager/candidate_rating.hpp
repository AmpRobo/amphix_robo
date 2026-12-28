// Copyright (c) Amphibious Robotics.
// Which of the topological candidates to follow.

#ifndef _CANDIDATE_RATING_HPP_
#define _CANDIDATE_RATING_HPP_

#include <cstddef>
#include <vector>

namespace amphix
{

/* What is wrong with a candidate, the least first. The optimizer weighs these
 * against the rest, so any of them can be left in its result. */
enum class CandidateProblem {
  None = 0,
  TooCloseToAgent,    // of a detour
  BodyTooCloseToMap,  // the units behind the head, not the head
  CollidesWithMap,
};

struct CandidateRating
{
  CandidateProblem problem = CandidateProblem::None;
  double duration = 0.0;            // [s]
  double jerk = 0.0;                // integral of the squared jerk [m^2/s^5]
  double heading_rate_ratio = 1.0;  // peak yaw / pitch rate over its limit, at least 1
};

/* Time and jerk by the weights the optimizer trades them off with, scaled by how
 * far the tangent turns too fast: a taut detour can be quick and smooth and still
 * be untrackable.
 *
 * The jerk alone does not do. For the same shape its integral falls with the
 * fifth power of the duration, so a slow candidate looks smooth whatever its
 * way: a loop of 13 m in 61 s had less of it than the direct 7 m in 19 s. */
inline double candidateCost(const CandidateRating & c, double w_time, double w_smooth)
{
  return (w_time * c.duration + w_smooth * c.jerk) * c.heading_rate_ratio;
}

/* Index of the candidate to follow: of those with the least problem the one of
 * least cost, the first of equal ones. 0 without any candidate. */
inline std::size_t bestCandidate(
  const std::vector<CandidateRating> & candidates, double w_time, double w_smooth)
{
  std::size_t best = 0;
  for (std::size_t i = 1; i < candidates.size(); ++i) {
    const CandidateRating & a = candidates[i];
    const CandidateRating & b = candidates[best];
    if (
      a.problem < b.problem || (a.problem == b.problem && candidateCost(a, w_time, w_smooth) <
                                                            candidateCost(b, w_time, w_smooth))) {
      best = i;
    }
  }
  return best;
}

}  // namespace amphix

#endif
