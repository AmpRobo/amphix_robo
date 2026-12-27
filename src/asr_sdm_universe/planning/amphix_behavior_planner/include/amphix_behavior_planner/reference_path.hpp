#pragma once

/// Polyline parameterized by arc length. Used for the robot's reference path and for the
/// predicted paths (intentions) of other agents. No ROS dependency.

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace amphix::behavior_planner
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
  /// The path of a trajectory that passes the points at `times` [s], one per point. It can be
  /// driven more slowly, but not faster.
  ReferencePath(const std::vector<Vec3> & points, const std::vector<double> & times);

  /// Where the robot came from before the start of the path, latest point first. The body still
  /// lies there when the path has just been replaced. Without it, the path extends straight
  /// backwards.
  void setHistory(const std::vector<Vec3> & points);

  bool empty() const { return points_.empty(); }
  std::size_t size() const { return points_.size(); }
  double length() const { return cumulative_.empty() ? 0.0 : cumulative_.back(); }
  const std::vector<Vec3> & points() const { return points_; }

  /// Position at arc length s. Past length() the last segment is extended; before 0 it is on the
  /// history, and the first segment (of the path, or the oldest of the history) is extended.
  Vec3 positionAt(double s) const;
  /// Unit tangent at arc length s, forward also on the history. Zero for a path with fewer than
  /// two points.
  Vec3 tangentAt(double s) const;

  /// [m/s] Speed of the trajectory at arc length s, between the points around it. Infinite without
  /// times. Outside [0, length()] that of the first / last segment.
  double speedLimitAt(double s) const;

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

  /// The same for the history, i being the later end: [history_[i + 1], history_[i]], s < 0.
  std::size_t historyIndex(double s) const;

  std::vector<Vec3> points_;
  std::vector<double> cumulative_;
  std::vector<double> speed_limits_;        ///< [m/s] per segment; empty without times
  std::vector<Vec3> history_;               ///< from the start of the path backwards
  std::vector<double> history_cumulative_;  ///< [m] distance back from the start of the path
};

}  // namespace amphix::behavior_planner
