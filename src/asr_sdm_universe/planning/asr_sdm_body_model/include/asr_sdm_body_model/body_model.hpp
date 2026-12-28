#pragma once

/// Where the body of the robot is, from its joint angles. No ROS dependency.
///
/// The robot is steered by its head. Behind it, units are joined by joints that turn in yaw and
/// pitch, and a controller (front-unit following, asr_sdm_head_following_control) turns them such
/// that the units follow the head. They do so only roughly: in a turn they leave its track. What
/// they do is known though. The controller turns the joints in proportion to the motion of the
/// head, so given the joint angles now and the way the head is going to take, the shape of the body
/// at every point of that way follows, however fast the robot goes there. PredictedBody holds it.
///
/// Two sets of lengths go into this, and they are not the same: those the controller calculates
/// with decide on the joint angles, those of the robot on where that puts the body.

#include <Eigen/Core>

#include <vector>

namespace amphix::body_model
{

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

/// Joint angles [rad], yaw and pitch of each joint in turn, starting behind the head: as in
/// /control/joint_states, where a joint turns the unit behind it by Rz(yaw) * Ry(pitch).
using JointAngles = std::vector<double>;

struct BodyModelParams
{
  // The robot (asr_sdm.urdf), along the straight body. The head frame is that of the odometry.
  int num_joints = 3;
  double front_length = 0.1;     ///< [m] head frame to nose
  double first_joint = 0.216;    ///< [m] head frame back to the yaw axis of the first joint
  double yaw_to_pitch = 0.038;   ///< [m] yaw axis back to the pitch axis of the same joint
  double joint_spacing = 0.301;  ///< [m] from one joint to the next
  double last_unit = 0.227;      ///< [m] pitch axis of the last joint back to the tail

  // The controller (kinematic_controller.* of asr_sdm_control_manager).
  double control_link_length = 0.25;  ///< [m] link_length
  double control_damping = 0.02;      ///< damping
  double joint_limit = 1.5707963;     ///< [rad] joint_limit

  /// [m] head frame to tail.
  double rearLength() const
  {
    return num_joints < 1 ? last_unit :
           first_joint + (num_joints - 1) * joint_spacing + yaw_to_pitch + last_unit;
  }
};

/// Head frame Rz(yaw) * Ry(pitch) with this body axis, without roll as the controller keeps it.
Mat3 headFrame(const Vec3 & axis);

/// The shapes the body takes while the head drives along a path, by arc length of the head.
class PredictedBody
{
public:
  /// Corners of the body axis: the nose, the yaw and pitch axis of each joint, the tail.
  int numCorners() const { return static_cast<int>(offsets_.size()); }
  /// [m] of each corner behind the nose, along the body.
  const std::vector<double> & cornerOffsets() const { return offsets_; }
  double length() const { return offsets_.back(); }  ///< [m] nose to tail

  double start() const { return start_; }
  double end() const { return start_ + spacing_ * (num_shapes_ - 1); }
  /// Whether the shape with the head at arc length s is known.
  bool covers(double s) const { return s >= start_ - 1e-6 && s <= end() + 1e-6; }

  // With the head at arc length s, clamped to [start(), end()] and between the shapes there:
  /// Corner i, from the nose (0) to the tail.
  Vec3 cornerAt(double s, int i) const;
  /// All of them. `corners` has room for numCorners().
  void cornersAt(double s, Vec3 * corners) const;
  /// Point of the body axis this far behind the nose, clamped to [0, length()].
  Vec3 pointAt(double s, double behind_nose) const;
  JointAngles anglesAt(double s) const;
  Vec3 headAxisAt(double s) const;

private:
  friend class BodyModel;

  double start_ = 0.0;
  double spacing_ = 1.0;
  int num_shapes_ = 0;
  int num_angles_ = 0;
  std::vector<double> offsets_;
  std::vector<Vec3> corners_;    ///< numCorners() per shape
  std::vector<Vec3> axes_;       ///< one per shape
  std::vector<double> angles_;   ///< num_angles_ per shape

  /// Index of the shape before s, and how far s is on the way to the next.
  int shapeAt(double s, double & ratio) const;
};

class BodyModel
{
public:
  /// Throws std::invalid_argument on lengths that make no robot.
  explicit BodyModel(const BodyModelParams & params = {});

  const BodyModelParams & params() const { return params_; }
  /// Joint angles a shape is made of: two per joint.
  std::size_t numAngles() const { return 2 * static_cast<std::size_t>(params_.num_joints); }

  /// Corners of the body axis (see PredictedBody) for these joint angles.
  std::vector<Vec3> corners(
    const Vec3 & head, const Mat3 & head_frame, const JointAngles & angles) const;

  /// Change of the joint angles while the head moves by `motion` [m] and turns by `rotation` [rad],
  /// both small and in the frame the head is given in. Not limited.
  JointAngles follow(
    const Mat3 & head_frame, const JointAngles & angles, const Vec3 & motion,
    const Vec3 & rotation) const;

  /// The head drives through `way`, points `spacing` apart, the first at arc length `start`. There
  /// it is with this body axis and these joint angles; from then on it points along the way.
  PredictedBody predict(
    const std::vector<Vec3> & way, double start, double spacing, const Vec3 & head_axis,
    const JointAngles & angles) const;

private:
  void fillCorners(
    const Vec3 & head, const Mat3 & head_frame, const double * angles, Vec3 * corners) const;
  void rates(
    const Mat3 & head_frame, const double * angles, const Vec3 & motion, const Vec3 & rotation,
    double * out) const;

  BodyModelParams params_;
  std::vector<double> offsets_;
};

}  // namespace amphix::body_model
