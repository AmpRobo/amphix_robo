#include "amphix_behavior_planner/reference_path.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <limits>

namespace amphix::behavior_planner
{

namespace
{

constexpr double kMergeDistance = 1e-6;

}  // namespace

ReferencePath::ReferencePath(const std::vector<Vec3> & points)
{
  points_.reserve(points.size());
  cumulative_.reserve(points.size());
  for (const Vec3 & p : points) {
    if (!points_.empty()) {
      const double step = (p - points_.back()).norm();
      if (step < kMergeDistance) {
        continue;
      }
      cumulative_.push_back(cumulative_.back() + step);
    } else {
      cumulative_.push_back(0.0);
    }
    points_.push_back(p);
  }
}

std::size_t ReferencePath::segmentIndex(double s) const
{
  // First point whose arc length is greater than s, minus one.
  const auto it = std::upper_bound(cumulative_.begin(), cumulative_.end(), s);
  const std::size_t i = it == cumulative_.begin() ? 0 : std::distance(cumulative_.begin(), it) - 1;
  return std::min(i, points_.size() - 2);
}

Vec3 ReferencePath::positionAt(double s) const
{
  if (points_.empty()) {
    return Vec3::Zero();
  }
  if (points_.size() == 1) {
    return points_.front();
  }
  const std::size_t i = segmentIndex(s);
  const double seg_len = cumulative_[i + 1] - cumulative_[i];
  const double t = (s - cumulative_[i]) / seg_len;  // < 0 or > 1 extends the end segments
  return points_[i] + t * (points_[i + 1] - points_[i]);
}

Vec3 ReferencePath::tangentAt(double s) const
{
  if (points_.size() < 2) {
    return Vec3::Zero();
  }
  const std::size_t i = segmentIndex(s);
  return (points_[i + 1] - points_[i]).normalized();
}

ReferencePath::Frame ReferencePath::frameAt(double s) const
{
  Frame frame;
  const Vec3 tangent = tangentAt(s);
  if (tangent.squaredNorm() < 0.5) {
    return frame;  // fewer than two points: world axes
  }
  frame.tangent = tangent;
  Vec3 left = Vec3::UnitZ().cross(tangent);
  if (left.norm() < 1e-6) {
    left = Vec3::UnitY();  // vertical segment
  }
  frame.left = left.normalized();
  frame.up = frame.tangent.cross(frame.left);
  return frame;
}

Vec3 ReferencePath::offsetPoint(double s, double lateral, double vertical) const
{
  if (lateral == 0.0 && vertical == 0.0) {
    return positionAt(s);
  }
  const Frame frame = frameAt(s);
  return positionAt(s) + lateral * frame.left + vertical * frame.up;
}

ReferencePath::Projection ReferencePath::project(const Vec3 & p) const
{
  return project(p, -std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity());
}

ReferencePath::Projection ReferencePath::project(const Vec3 & p, double s_min, double s_max) const
{
  Projection best;
  if (points_.empty()) {
    return best;
  }
  if (points_.size() == 1) {
    best.point = points_.front();
    best.distance = (p - best.point).norm();
    return best;
  }

  std::size_t first = 0;
  std::size_t last = points_.size() - 2;
  if (s_min > 0.0) {
    first = segmentIndex(s_min);
  }
  if (s_max < length()) {
    last = segmentIndex(s_max);
  }
  if (first > last) {
    std::swap(first, last);
  }

  best.distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = first; i <= last; ++i) {
    const Vec3 & a = points_[i];
    const Vec3 ab = points_[i + 1] - a;
    const double seg_len = cumulative_[i + 1] - cumulative_[i];
    const double t = std::clamp((p - a).dot(ab) / (seg_len * seg_len), 0.0, 1.0);
    const Vec3 q = a + t * ab;
    const double d = (p - q).norm();
    if (d < best.distance) {
      best.distance = d;
      best.point = q;
      best.s = cumulative_[i] + t * seg_len;
    }
  }
  return best;
}

}  // namespace amphix::behavior_planner
