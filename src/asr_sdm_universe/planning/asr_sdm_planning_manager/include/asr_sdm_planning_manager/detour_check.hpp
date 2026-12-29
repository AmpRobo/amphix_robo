// Copyright (c) Amphibious Robotics.
// Whether a trajectory optimized along a guide can be driven.

#ifndef _DETOUR_CHECK_HPP_
#define _DETOUR_CHECK_HPP_

#include <limits>
#include <string>

namespace amphix
{

struct DetourLimits
{
  double max_heading_rate_ratio = 1.5;  // of manager.max_yaw_rate / max_pitch_rate
  double max_length_ratio = 1.4;        // of the length of the guide
};

struct DetourMeasures
{
  // [m] beyond the keep-out radius of the closest agent
  double keep_out_clearance = std::numeric_limits<double>::infinity();
  bool collides = false;            // the head, with the map
  double heading_rate_ratio = 1.0;  // peak yaw / pitch rate over its limit
  double length = 0.0;              // [m]
  double guide_length = 0.0;        // [m]
};

/* What is wrong with it, empty if nothing is. The optimizer only trades these off
 * against each other.
 *
 * The length is not among its costs at all. Where the guide bends more sharply
 * than the robot can turn, it may leave the guide, pass the agent on the side the
 * robot is heading for, and come back in a loop. That keeps clear of everything
 * and turns slowly enough, but took 50 s instead of 23 s. Good detours were up to
 * 1.29 times as long as their guides, and loops 1.43 times or more. */
inline std::string detourProblem(const DetourMeasures & m, const DetourLimits & limits)
{
  if (m.keep_out_clearance < 0.0) {
    return "comes " + std::to_string(-m.keep_out_clearance) + " m too close to an agent";
  }
  if (m.collides) return "collides with the map";
  if (m.heading_rate_ratio > limits.max_heading_rate_ratio) {
    return "turns " + std::to_string(m.heading_rate_ratio) + " times too fast";
  }
  if (m.length > limits.max_length_ratio * m.guide_length) {
    return "is " + std::to_string(m.length) + " m long instead of " +
           std::to_string(m.guide_length) + " m";
  }
  return "";
}

}  // namespace amphix

#endif
