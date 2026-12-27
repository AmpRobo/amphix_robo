#include "amphix_behavior_planner/reference_path.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace amphix::behavior_planner
{

namespace
{

constexpr double kMergeDistance = 1e-6;

}  // namespace

ReferencePath::ReferencePath(const std::vector<Vec3> & points)
: ReferencePath(points, {})
{
}

ReferencePath::ReferencePath(const std::vector<Vec3> & points, const std::vector<double> & times)
{
  if (!times.empty() && times.size() != points.size()) {
    throw std::invalid_argument("a reference path needs one time per point, or none");
  }
  points_.reserve(points.size());
  cumulative_.reserve(points.size());
  double time = 0.0;  // of the last point kept
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Vec3 & p = points[i];
    if (!points_.empty()) {
      const double step = (p - points_.back()).norm();
      if (step < kMergeDistance) {
        continue;
      }
      cumulative_.push_back(cumulative_.back() + step);
      if (!times.empty()) {
        const double duration = times[i] - time;
        speed_limits_.push_back(
          duration > 0.0 ? step / duration : std::numeric_limits<double>::infinity());
      }
    } else {
      cumulative_.push_back(0.0);
    }
    points_.push_back(p);
    time = times.empty() ? 0.0 : times[i];
  }
}

double ReferencePath::speedLimitAt(double s) const
{
  return speed_limits_.empty() ? std::numeric_limits<double>::infinity() :
         speed_limits_[segmentIndex(s)];
}

void ReferencePath::setHistory(const std::vector<Vec3> & points)
{
  history_.clear();
  history_cumulative_.clear();
  if (points_.size() < 2) {
    return;
  }
  history_.push_back(points_.front());
  history_cumulative_.push_back(0.0);
  for (const Vec3 & p : points) {
    const double step = (p - history_.back()).norm();
    if (step < kMergeDistance) {
      continue;
    }
    history_cumulative_.push_back(history_cumulative_.back() + step);
    history_.push_back(p);
  }
  if (history_.size() < 2) {
    history_.clear();
    history_cumulative_.clear();
  }
}

std::size_t ReferencePath::historyIndex(double s) const
{
  const auto it =
    std::upper_bound(history_cumulative_.begin(), history_cumulative_.end(), -s);
  const std::size_t i =
    it == history_cumulative_.begin() ? 0 : std::distance(history_cumulative_.begin(), it) - 1;
  return std::min(i, history_.size() - 2);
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
  if (s < 0.0 && !history_.empty()) {
    const std::size_t k = historyIndex(s);
    const double t =
      (-s - history_cumulative_[k]) / (history_cumulative_[k + 1] - history_cumulative_[k]);
    return history_[k] + t * (history_[k + 1] - history_[k]);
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
  if (s < 0.0 && !history_.empty()) {
    const std::size_t k = historyIndex(s);
    return (history_[k] - history_[k + 1]).normalized();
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
