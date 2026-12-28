// Copyright (c) Amphibious Robotics.
// Where the body of the robot comes too close to the map while it follows the head.

#ifndef _BODY_CLEARANCE_HPP_
#define _BODY_CLEARANCE_HPP_

#include <Eigen/Core>
#include <asr_sdm_body_model/body_model.hpp>
#include <asr_sdm_planning_manager/keep_out.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

namespace amphix
{

/* The trajectory is the way of the head, and only the head is on it: in a turn
 * the units behind leave it, the tail swinging out by up to a decimetre. */
struct BodyConflict
{
  double travel = 0.0;    // [m] the head still drives until the body gets too close
  double distance = 0.0;  // [m] of the body axis to the obstacle, at the closest
  Eigen::Vector3d point = Eigen::Vector3d::Zero();  // of the body axis then
};

using MapDistance = std::function<double(const Eigen::Vector3d &)>;
using MapKnown = std::function<bool(const Eigen::Vector3d &)>;

/* Every stretch of the way on which some of the body is closer to an obstacle
 * than clearance, by its closest moment. distance(p) is the distance of p to the
 * closest obstacle, known(p) whether the map is current at p; the head drives up
 * to horizon [m] on. A body that is too close already may stay that close: it
 * has to be able to leave. */
inline std::vector<BodyConflict> bodyConflicts(
  const body_model::PredictedBody & body, double clearance, double horizon,
  const MapDistance & distance, const MapKnown & known)
{
  constexpr double kStep = 0.1;        // [m] along the way and along the body
  constexpr double kAsClose = 0.02;    // [m]
  const auto closest = [&](double travel) {
    BodyConflict at;
    at.travel = travel;
    at.distance = std::numeric_limits<double>::infinity();
    const int n = std::max(1, static_cast<int>(std::ceil(body.length() / kStep)));
    for (int i = 0; i <= n; ++i) {
      const Eigen::Vector3d p = body.pointAt(body.start() + travel, body.length() * i / n);
      if (!known(p)) continue;
      const double d = distance(p);
      if (d < at.distance) {
        at.distance = d;
        at.point = p;
      }
    }
    return at;
  };

  const double allowed = std::min(clearance, closest(0.0).distance - kAsClose);
  const double end = std::min(horizon, body.end() - body.start());
  std::vector<BodyConflict> conflicts;
  bool in_conflict = false;
  for (int k = 1; k * kStep <= end + 1.0e-9; ++k) {
    const BodyConflict at = closest(k * kStep);
    if (at.distance >= allowed) {
      in_conflict = false;
      continue;
    }
    if (!in_conflict) {
      conflicts.push_back(at);
    } else if (at.distance < conflicts.back().distance) {
      // When it happens is when it starts.
      conflicts.back().distance = at.distance;
      conflicts.back().point = at.point;
    }
    in_conflict = true;
  }
  return conflicts;
}

/* The smallest distance of all of them, infinite without any. */
inline double closestOf(const std::vector<BodyConflict> & conflicts)
{
  double distance = std::numeric_limits<double>::infinity();
  for (const BodyConflict & conflict : conflicts) distance = std::min(distance, conflict.distance);
  return distance;
}

/* A sphere that the trajectory `way` has to leave by `shift` [m], away from the
 * obstacle, beside the place of the conflict. The body moves aside with it by
 * about as much. The sphere is as large as the turns the robot can drive, so
 * that the trajectory can follow its surface.
 *
 * The optimizer goes by the closest obstacle only, and wants `wanted` [m] to it.
 * Where the trajectory passes closer than that, it has settled for less already.
 * The margin of the sphere has the same shortfall on top, or the obstacle itself
 * would be the closer one and the sphere would change nothing. */
inline KeepOut pushAway(
  const BodyConflict & conflict, const std::vector<Eigen::Vector3d> & way, double shift,
  double wanted, const MapDistance & distance, double radius = 1.0)
{
  Eigen::Vector3d beside = conflict.point;
  double closest = std::numeric_limits<double>::infinity();
  for (const Eigen::Vector3d & p : way) {
    const double d = (p - conflict.point).norm();
    if (d < closest) {
      closest = d;
      beside = p;
    }
  }
  constexpr double kProbe = 0.1;  // [m] a voxel
  Eigen::Vector3d away = Eigen::Vector3d::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3d step = kProbe * Eigen::Vector3d::Unit(axis);
    const double ahead = distance(conflict.point + step);
    const double behind = distance(conflict.point - step);
    if (std::isfinite(ahead) && std::isfinite(behind)) away(axis) = ahead - behind;
  }
  if (away.norm() < 1.0e-6) away = beside - conflict.point;  // right between obstacles
  if (away.norm() < 1.0e-6) away = Eigen::Vector3d::UnitZ();
  KeepOut sphere;
  sphere.radius = radius;
  sphere.margin = std::max(wanted - distance(beside), 0.0);
  sphere.center = beside - (radius - shift) * away.normalized();
  return sphere;
}

}  // namespace amphix

#endif
