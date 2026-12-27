// Copyright (c) Amphibious Robotics.
// Places the trajectory stays out of because an agent is there, or is going to be.

#ifndef _KEEP_OUT_HPP_
#define _KEEP_OUT_HPP_

#include <Eigen/Core>

namespace amphix
{

struct KeepOut
{
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  double radius = 0.0;  // [m] never closer
  double margin = 0.0;  // [m] rather further away than radius by this much
  double until = 0.0;   // [s] when the agent has left it; 0: it stays
};

/* Whether a trajectory that is at position, moving with velocity, at time now
 * [s] still has to stay out of it. A moving agent has left at some time; without
 * that the robot would go on avoiding where it once was. */
inline bool stillKeptOut(
  const KeepOut & keep_out, const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
  double now)
{
  if (keep_out.until > 0.0 && now > keep_out.until) return false;
  const double speed = velocity.norm();
  if (speed < 1.0e-6) return true;
  return (keep_out.center - position).dot(velocity) / speed >= -keep_out.radius;
}

}  // namespace amphix

#endif
