#pragma once

/// Polyline parameterized by arc length. Used for the robot's reference path and for the
/// predicted paths (intentions) of other agents. No ROS dependency.

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace amphix::velocity_planner
{

using Vec3 = Eigen::Vector3d;

class ReferencePath
{
public:
  struct Projection
  {
    double s = 0.0;         ///< arc length of the closest point
    double distance = 0.0;  ///< distance from the query point to the path
    Vec3 point = Vec3::Zero();
  };

  ReferencePath() = default;
  /// Consecutive points closer than 1e-6 m are merged.
  explicit ReferencePath(const std::vector<Vec3> & points);

  bool empty() const { return points_.empty(); }
  std::size_t size() const { return points_.size(); }
  double length() const { return cumulative_.empty() ? 0.0 : cumulative_.back(); }
  const std::vector<Vec3> & points() const { return points_; }

  /// Position at arc length s. Outside [0, length()] the first / last segment is extended.
  Vec3 positionAt(double s) const;
  /// Unit tangent at arc length s. Zero for a path with fewer than two points.
  Vec3 tangentAt(double s) const;

  /// Right-handed frame of the path at arc length s: tangent, left (horizontal, world up x tangent)
  /// and up (tangent x left). A vertical segment takes world +y as its left.
  /// The lateral (left) and vertical (up) offsets of the steering model are measured in it.
  struct Frame
  {
    Vec3 tangent = Vec3::UnitX();
    Vec3 left = Vec3::UnitY();
    Vec3 up = Vec3::UnitZ();
  };
  Frame frameAt(double s) const;
  /// positionAt(s) + lateral * left + vertical * up.
  Vec3 offsetPoint(double s, double lateral, double vertical) const;

  /// Closest point on the polyline (no extension past the ends).
  Projection project(const Vec3 & p) const;
  /// Same, but only segments that overlap [s_min, s_max] are searched.
  Projection project(const Vec3 & p, double s_min, double s_max) const;

private:
  /// Index i of the segment [points_[i], points_[i + 1]] that contains s (clamped).
  std::size_t segmentIndex(double s) const;

  std::vector<Vec3> points_;
  std::vector<double> cumulative_;
};

}  // namespace amphix::velocity_planner
