#include "asr_sdm_body_model/body_model.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace amphix::body_model
{

namespace
{

Mat3 rotationY(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  Mat3 m;
  m << c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c;
  return m;
}

Mat3 rotationZ(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  Mat3 m;
  m << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  return m;
}

/// Rotation vector from one frame to the next, for less than a quarter turn.
Vec3 rotationBetween(const Mat3 & from, const Mat3 & to)
{
  const Vec3 axis = 0.5 * (from.col(0).cross(to.col(0)) + from.col(1).cross(to.col(1)) +
    from.col(2).cross(to.col(2)));
  const double sine = axis.norm();
  return sine < 1e-9 ? axis : Vec3(axis / sine * std::asin(std::min(sine, 1.0)));
}

}  // namespace

Mat3 headFrame(const Vec3 & axis)
{
  const Vec3 x = axis.normalized();
  // Rz(yaw) * Ry(pitch) keeps its y axis horizontal.
  Vec3 y = Vec3::UnitZ().cross(x);
  y = y.norm() < 1e-6 ? Vec3::UnitY() : y.normalized();
  Mat3 frame;
  frame.col(0) = x;
  frame.col(1) = y;
  frame.col(2) = x.cross(y);
  return frame;
}

// ------------------------------------------------------------------------------------------------
// PredictedBody

int PredictedBody::shapeAt(double s, double & ratio) const
{
  if (num_shapes_ < 2) {
    ratio = 0.0;
    return 0;
  }
  const double last = static_cast<double>(num_shapes_ - 1);
  const double x = std::clamp((s - start_) / spacing_, 0.0, last);
  const int k = std::min(static_cast<int>(x), num_shapes_ - 2);
  ratio = x - k;
  return k;
}

Vec3 PredictedBody::cornerAt(double s, int i) const
{
  double ratio = 0.0;
  const int k = shapeAt(s, ratio);
  const Vec3 & a = corners_[k * numCorners() + i];
  if (ratio == 0.0) {
    return a;
  }
  return a + ratio * (corners_[(k + 1) * numCorners() + i] - a);
}

void PredictedBody::cornersAt(double s, Vec3 * corners) const
{
  double ratio = 0.0;
  const int k = shapeAt(s, ratio);
  const int n = numCorners();
  const Vec3 * a = &corners_[k * n];
  const Vec3 * b = ratio == 0.0 ? a : a + n;
  for (int i = 0; i < n; ++i) {
    corners[i] = a[i] + ratio * (b[i] - a[i]);
  }
}

Vec3 PredictedBody::pointAt(double s, double behind_nose) const
{
  const double behind = std::clamp(behind_nose, 0.0, length());
  int i = 1;
  while (i + 1 < numCorners() && offsets_[i] < behind) {
    ++i;
  }
  const double t = (behind - offsets_[i - 1]) / (offsets_[i] - offsets_[i - 1]);
  double ratio = 0.0;
  const int k = shapeAt(s, ratio);
  const Vec3 * a = &corners_[k * numCorners()];
  const Vec3 p = a[i - 1] + t * (a[i] - a[i - 1]);
  if (ratio == 0.0) {
    return p;
  }
  const Vec3 * b = a + numCorners();
  const Vec3 q = b[i - 1] + t * (b[i] - b[i - 1]);
  return p + ratio * (q - p);
}

JointAngles PredictedBody::anglesAt(double s) const
{
  double ratio = 0.0;
  const int k = shapeAt(s, ratio);
  JointAngles angles(num_angles_);
  for (int i = 0; i < num_angles_; ++i) {
    const double a = angles_[k * num_angles_ + i];
    angles[i] = ratio == 0.0 ? a : a + ratio * (angles_[(k + 1) * num_angles_ + i] - a);
  }
  return angles;
}

Vec3 PredictedBody::headAxisAt(double s) const
{
  double ratio = 0.0;
  const int k = shapeAt(s, ratio);
  if (ratio == 0.0) {
    return axes_[k];
  }
  return (axes_[k] + ratio * (axes_[k + 1] - axes_[k])).normalized();
}

// ------------------------------------------------------------------------------------------------
// BodyModel

BodyModel::BodyModel(const BodyModelParams & params)
: params_(params)
{
  const BodyModelParams & p = params_;
  if (p.num_joints < 1 || p.front_length <= 0.0 || p.first_joint <= 0.0 || p.yaw_to_pitch <= 0.0 ||
    p.joint_spacing <= p.yaw_to_pitch || p.last_unit <= 0.0)
  {
    throw std::invalid_argument("the body needs at least one joint and positive lengths");
  }
  if (p.control_link_length <= 0.0 || p.control_damping < 0.0 || p.joint_limit <= 0.0) {
    throw std::invalid_argument(
      "the control link length and joint limit must be > 0, the damping >= 0");
  }
  offsets_.push_back(0.0);
  for (int j = 0; j < p.num_joints; ++j) {
    const double yaw_axis = p.front_length + p.first_joint + j * p.joint_spacing;
    offsets_.push_back(yaw_axis);
    offsets_.push_back(yaw_axis + p.yaw_to_pitch);
  }
  offsets_.push_back(offsets_.back() + p.last_unit);
}

void BodyModel::fillCorners(
  const Vec3 & head, const Mat3 & head_frame, const double * angles, Vec3 * corners) const
{
  const BodyModelParams & p = params_;
  Mat3 frame = head_frame;
  corners[0] = head + p.front_length * frame.col(0);
  Vec3 joint = head - p.first_joint * frame.col(0);
  for (int j = 0; j < p.num_joints; ++j) {
    corners[1 + 2 * j] = joint;
    frame = frame * rotationZ(angles[2 * j]);
    joint -= p.yaw_to_pitch * frame.col(0);
    corners[2 + 2 * j] = joint;
    frame = frame * rotationY(angles[2 * j + 1]);
    joint -= (j + 1 < p.num_joints ? p.joint_spacing - p.yaw_to_pitch : p.last_unit) * frame.col(0);
  }
  corners[1 + 2 * p.num_joints] = joint;
}

std::vector<Vec3> BodyModel::corners(
  const Vec3 & head, const Mat3 & head_frame, const JointAngles & angles) const
{
  if (angles.size() != numAngles()) {
    throw std::invalid_argument("two angles per joint needed");
  }
  std::vector<Vec3> corners(offsets_.size());
  fillCorners(head, head_frame, angles.data(), corners.data());
  return corners;
}

/// FrontUnitFollowingController3D::computeJointVelocity(), per motion of the head instead of per
/// time: the middle of each link is to move along the link. Its joint angles have the other sign.
void BodyModel::rates(
  const Mat3 & head_frame, const double * angles, const Vec3 & motion, const Vec3 & rotation,
  double * out) const
{
  const double length = params_.control_link_length;
  const double damping = params_.control_damping * params_.control_damping;
  Mat3 frame = head_frame;
  Vec3 omega = rotation;                                       // of the unit in front
  Vec3 joint = motion - length * omega.cross(frame.col(0));    // motion of the joint behind it
  for (int j = 0; j < params_.num_joints; ++j) {
    const double pitch = angles[2 * j + 1];
    frame = frame * rotationZ(angles[2 * j]) * rotationY(pitch);
    const Vec3 axis = frame.col(0);
    const Vec3 pitch_axis = frame.col(1);
    const Vec3 yaw_axis = std::cos(pitch) * frame.col(2) - std::sin(pitch) * axis;
    const auto across = [&axis](const Vec3 & v) -> Vec3 {return v - axis.dot(v) * axis;};

    const Vec3 needed = 2.0 / length * axis.cross(joint) - across(omega);
    const Vec3 by_pitch = across(pitch_axis);
    const Vec3 by_yaw = across(yaw_axis);
    const double a00 = by_pitch.squaredNorm() + damping;
    const double a01 = by_pitch.dot(by_yaw);
    const double a11 = by_yaw.squaredNorm() + damping;
    const double b0 = by_pitch.dot(needed);
    const double b1 = by_yaw.dot(needed);
    const double det = a00 * a11 - a01 * a01;
    const double pitch_rate = std::abs(det) < 1e-12 ? 0.0 : (a11 * b0 - a01 * b1) / det;
    const double yaw_rate = std::abs(det) < 1e-12 ? 0.0 : (a00 * b1 - a01 * b0) / det;
    out[2 * j] = yaw_rate;
    out[2 * j + 1] = pitch_rate;

    omega += pitch_rate * pitch_axis + yaw_rate * yaw_axis;
    joint -= length * omega.cross(axis);
  }
}

JointAngles BodyModel::follow(
  const Mat3 & head_frame, const JointAngles & angles, const Vec3 & motion,
  const Vec3 & rotation) const
{
  if (angles.size() != numAngles()) {
    throw std::invalid_argument("two angles per joint needed");
  }
  JointAngles change(angles.size());
  rates(head_frame, angles.data(), motion, rotation, change.data());
  return change;
}

PredictedBody BodyModel::predict(
  const std::vector<Vec3> & way, double start, double spacing, const Vec3 & head_axis,
  const JointAngles & angles) const
{
  if (way.empty() || spacing <= 0.0 || angles.size() != numAngles()) {
    throw std::invalid_argument("a way, a spacing > 0 and two angles per joint needed");
  }
  const int n = static_cast<int>(way.size());
  const int num_angles = static_cast<int>(angles.size());
  const int num_corners = static_cast<int>(offsets_.size());

  PredictedBody body;
  body.start_ = start;
  body.spacing_ = spacing;
  body.num_shapes_ = n;
  body.num_angles_ = num_angles;
  body.offsets_ = offsets_;
  body.corners_.resize(static_cast<std::size_t>(n) * num_corners);
  body.axes_.resize(n);
  body.angles_.resize(static_cast<std::size_t>(n) * num_angles);

  /// Along the way: across the corners of a polyline, half a spacing to each side at least.
  const auto axisAt = [&](int i, const Vec3 & before) -> Vec3 {
      const Vec3 chord = way[std::min(i + 1, n - 1)] - way[i - 1];
      return chord.norm() < 1e-6 ? before : chord.normalized();
    };

  JointAngles q = angles;
  JointAngles middle(q.size());
  JointAngles rate(q.size());
  body.axes_[0] = head_axis.norm() > 1e-6 ? head_axis.normalized() :
    n > 1 ? axisAt(1, Vec3::UnitX()) : Vec3::UnitX();
  Mat3 frame = headFrame(body.axes_[0]);
  for (int i = 0; ; ) {
    fillCorners(way[i], frame, q.data(), &body.corners_[static_cast<std::size_t>(i) * num_corners]);
    std::copy(
      q.begin(), q.end(), body.angles_.begin() + static_cast<std::ptrdiff_t>(i) * num_angles);
    if (++i >= n) {
      return body;
    }
    body.axes_[i] = axisAt(i, body.axes_[i - 1]);
    const Mat3 next = headFrame(body.axes_[i]);
    const Vec3 motion = way[i] - way[i - 1];
    const Vec3 rotation = rotationBetween(frame, next);
    // Midpoint rule: half the step with the angles at its start, all of it with those halfway.
    rates(frame, q.data(), motion, rotation, rate.data());
    for (int a = 0; a < num_angles; ++a) {
      middle[a] = q[a] + 0.5 * rate[a];
    }
    const Vec3 between = body.axes_[i - 1] + body.axes_[i];
    rates(
      between.norm() < 1e-6 ? next : headFrame(between), middle.data(), motion, rotation,
      rate.data());
    for (int a = 0; a < num_angles; ++a) {
      q[a] = std::clamp(q[a] + rate[a], -params_.joint_limit, params_.joint_limit);
    }
    frame = next;
  }
}

}  // namespace amphix::body_model
