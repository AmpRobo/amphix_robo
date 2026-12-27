// Copyright (c) Amphibious Robotics.
// Free space beside the reference path, for the detours of the behavior planner.

#ifndef _REFERENCE_CORRIDOR_HPP_
#define _REFERENCE_CORRIDOR_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

namespace amphix
{

/* Polyline by arc length. The frame is the one amphix_behavior_planner measures
 * its offsets in (ReferencePath::frameAt): tangent, left = world up x tangent,
 * up = tangent x left. */
class ReferenceLine
{
public:
  struct Frame
  {
    Eigen::Vector3d tangent = Eigen::Vector3d::UnitX();
    Eigen::Vector3d left = Eigen::Vector3d::UnitY();
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  };
  struct Projection
  {
    double s = 0.0;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
  };

  ReferenceLine() = default;
  explicit ReferenceLine(const std::vector<Eigen::Vector3d> & points)
  {
    for (const Eigen::Vector3d & p : points) {
      const double step = points_.empty() ? 0.0 : (p - points_.back()).norm();
      if (!points_.empty() && step < 1.0e-6) continue;
      arc_.push_back(arc_.empty() ? 0.0 : arc_.back() + step);
      points_.push_back(p);
    }
  }

  bool valid() const { return points_.size() >= 2; }
  double length() const { return arc_.empty() ? 0.0 : arc_.back(); }

  Eigen::Vector3d positionAt(double s) const
  {
    const size_t i = segment(s);
    const double ratio = std::clamp((s - arc_[i]) / (arc_[i + 1] - arc_[i]), 0.0, 1.0);
    return points_[i] + ratio * (points_[i + 1] - points_[i]);
  }

  Frame frameAt(double s) const
  {
    const size_t i = segment(s);
    Frame frame;
    frame.tangent = (points_[i + 1] - points_[i]).normalized();
    const Eigen::Vector3d left = Eigen::Vector3d::UnitZ().cross(frame.tangent);
    frame.left = left.norm() < 1.0e-6 ? Eigen::Vector3d::UnitY() : left.normalized();
    frame.up = frame.tangent.cross(frame.left);
    return frame;
  }

  Projection project(const Eigen::Vector3d & p) const
  {
    Projection best;
    double best_distance = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i + 1 < points_.size(); ++i) {
      const Eigen::Vector3d edge = points_[i + 1] - points_[i];
      const double t = std::clamp((p - points_[i]).dot(edge) / edge.squaredNorm(), 0.0, 1.0);
      const Eigen::Vector3d q = points_[i] + t * edge;
      const double distance = (p - q).norm();
      if (distance < best_distance) {
        best_distance = distance;
        best.point = q;
        best.s = arc_[i] + t * (arc_[i + 1] - arc_[i]);
      }
    }
    return best;
  }

private:
  size_t segment(double s) const
  {
    const auto it = std::upper_bound(arc_.begin(), arc_.end(), s);
    const size_t i = it == arc_.begin() ? 0 : static_cast<size_t>(it - arc_.begin()) - 1;
    return std::min(i, points_.size() - 2);
  }

  std::vector<Eigen::Vector3d> points_;
  std::vector<double> arc_;
};

struct CorridorSample
{
  double left = 0.0;
  double right = 0.0;
  double up = 0.0;
  double down = 0.0;
  // From the path to the nominal one.
  double nominal_left = 0.0;
  double nominal_up = 0.0;
};

struct CorridorLimits
{
  double half_width = 1.0;   // [m] from the nominal path
  double half_height = 0.5;  // [m]
  double clearance = 0.3;    // [m] to obstacles
  double step = 0.1;         // [m] between the map queries
};

/* How far the path can be moved to each side at arc length s: up to an obstacle
 * or the edge of the known map, and never further than the limits from the
 * nominal path. That is the path without the detours around agents. Measured
 * from the current path instead, one detour after the other could carry the
 * robot away without end.
 *
 * distance(p) is the distance to the closest obstacle, known(p) whether the map
 * is current at p. */
inline CorridorSample corridorAt(
  const ReferenceLine & path, const ReferenceLine & nominal, double s,
  const CorridorLimits & limits, const std::function<double(const Eigen::Vector3d &)> & distance,
  const std::function<bool(const Eigen::Vector3d &)> & known)
{
  const Eigen::Vector3d center = path.positionAt(s);
  const ReferenceLine::Frame frame = path.frameAt(s);
  Eigen::Vector3d moved = Eigen::Vector3d::Zero();
  if (nominal.valid()) moved = center - nominal.project(center).point;

  const auto room = [&](const Eigen::Vector3d & side, double limit) {
    limit -= moved.dot(side);
    double last_distance = distance(center);
    double free = 0.0;
    for (int k = 1; free < limit; ++k) {
      const double offset = std::min(k * limits.step, limit);
      const Eigen::Vector3d p = center + offset * side;
      if (!known(p)) break;
      const double d = distance(p);
      // Where the path itself passes close to an obstacle, away from it is fine.
      if (d < limits.clearance && d <= last_distance) break;
      last_distance = d;
      free = offset;
    }
    return free;
  };
  return CorridorSample{
    room(frame.left, limits.half_width), room(-frame.left, limits.half_width),
    room(frame.up, limits.half_height), room(-frame.up, limits.half_height),
    -moved.dot(frame.left), -moved.dot(frame.up)};
}

}  // namespace amphix

#endif
