#include "asr_sdm_kinematic_dynamic_model/asr_sdm_kinematic_model.hpp"

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/joint/joint-collection.hpp>
#include <pinocchio/spatial/inertia.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace amphix
{

namespace
{

constexpr double kHalfPi = 1.5707963267948966;

pinocchio::SE3 translationX(double x)
{
  return pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(x, 0.0, 0.0));
}

std::string jointName(std::size_t joint, const char * suffix)
{
  return "joint" + std::to_string(joint) + "_" + std::string(suffix);
}

}  // namespace

AsrSdmKinematicModel::AsrSdmKinematicModel(const AsrSdmKinematicModelParameters & params)
: params_(params)
{
  if (params_.num_links < 2) {
    throw std::invalid_argument(
            "num_links must be at least 2, got " + std::to_string(params_.num_links));
  }
  build();
  data_ = Data(model_);
}

void AsrSdmKinematicModel::build()
{
  using pinocchio::JointIndex;
  using pinocchio::SE3;

  model_.name = "asr_sdm_kinematic_model";
  yaw_joint_ids_.resize(numJoints());
  pitch_joint_ids_.resize(numJoints());
  body_point_frame_ids_.resize(numPoints());

  const double link_length = params_.link_length;
  // Negated axes reproduce the Rz(-theta_yaw) * Ry(-theta_pitch) convention, so a
  // Pinocchio joint coordinate is the very same number as the physical angle.
  const Eigen::Vector3d yaw_axis(0.0, 0.0, -1.0);
  const Eigen::Vector3d pitch_axis(0.0, -1.0, 0.0);

  // A link spans from its own frame origin towards -x, hence the cylinder (built
  // along z) is rotated onto x and shifted back by half a link.
  const SE3 link_body_placement(
    Eigen::Matrix3d(Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitY())),
    Eigen::Vector3d(-0.5 * link_length, 0.0, 0.0));
  const pinocchio::Inertia link_inertia =
    pinocchio::Inertia::FromCylinder(params_.link_mass, params_.link_radius, link_length);

  const Eigen::VectorXd joint_effort = Eigen::VectorXd::Constant(1, params_.joint_effort_limit);
  const Eigen::VectorXd joint_velocity = Eigen::VectorXd::Constant(1, params_.joint_velocity_limit);
  const Eigen::VectorXd joint_lower = Eigen::VectorXd::Constant(1, -params_.joint_limit);
  const Eigen::VectorXd joint_upper = Eigen::VectorXd::Constant(1, params_.joint_limit);

  head_joint_id_ =
    model_.addJoint(0, pinocchio::JointModelFreeFlyer(), SE3::Identity(), "head_joint");
  model_.addJointFrame(head_joint_id_);
  model_.appendBodyToJoint(head_joint_id_, link_inertia, link_body_placement);
  model_.addBodyFrame("link_0", head_joint_id_, SE3::Identity());
  body_point_frame_ids_[0] = model_.addFrame(
    pinocchio::Frame("body_point_0", head_joint_id_, SE3::Identity(), pinocchio::OP_FRAME));

  for (std::size_t joint = 0; joint < numJoints(); ++joint) {
    const JointIndex parent = joint == 0 ? head_joint_id_ : pitch_joint_ids_[joint - 1];

    yaw_joint_ids_[joint] = model_.addJoint(
      parent, pinocchio::JointModelRevoluteUnaligned(yaw_axis), translationX(-link_length),
      jointName(joint, "yaw"), joint_effort, joint_velocity, joint_lower, joint_upper);
    model_.addJointFrame(yaw_joint_ids_[joint]);

    pitch_joint_ids_[joint] = model_.addJoint(
      yaw_joint_ids_[joint], pinocchio::JointModelRevoluteUnaligned(pitch_axis), SE3::Identity(),
      jointName(joint, "pitch"), joint_effort, joint_velocity, joint_lower, joint_upper);
    model_.addJointFrame(pitch_joint_ids_[joint]);

    model_.appendBodyToJoint(pitch_joint_ids_[joint], link_inertia, link_body_placement);
    model_.addBodyFrame(
      "link_" + std::to_string(joint + 1), pitch_joint_ids_[joint], SE3::Identity());
    body_point_frame_ids_[joint + 1] = model_.addFrame(
      pinocchio::Frame(
        "body_point_" + std::to_string(joint + 1), pitch_joint_ids_[joint], SE3::Identity(),
        pinocchio::OP_FRAME));
  }

  body_point_frame_ids_[numPoints() - 1] = model_.addFrame(
    pinocchio::Frame(
      "body_point_" + std::to_string(numPoints() - 1), pitch_joint_ids_[numJoints() - 1],
      translationX(-link_length), pinocchio::OP_FRAME));
}

Eigen::VectorXd AsrSdmKinematicModel::neutralConfiguration() const
{
  return pinocchio::neutral(model_);
}

Eigen::VectorXd AsrSdmKinematicModel::toConfiguration(
  const Eigen::Vector3d & head_position, const Eigen::Matrix3d & head_frame,
  const JointVector & theta) const
{
  Eigen::VectorXd q = Eigen::VectorXd::Zero(model_.nq);

  Eigen::Quaterniond orientation(head_frame);
  orientation.normalize();

  const int head_idx = model_.joints[head_joint_id_].idx_q();
  q.segment<3>(head_idx) = head_position;
  q[head_idx + 3] = orientation.x();
  q[head_idx + 4] = orientation.y();
  q[head_idx + 5] = orientation.z();
  q[head_idx + 6] = orientation.w();

  for (std::size_t joint = 0; joint < numJoints(); ++joint) {
    q[model_.joints[yaw_joint_ids_[joint]].idx_q()] =
      theta[static_cast<int>(yawIndex(joint))];
    q[model_.joints[pitch_joint_ids_[joint]].idx_q()] =
      theta[static_cast<int>(pitchIndex(joint))];
  }
  return q;
}

Eigen::VectorXd AsrSdmKinematicModel::toVelocity(
  double linear_velocity, double pitch_rate, double yaw_rate, const JointVector & theta_dot,
  double roll_rate) const
{
  Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);

  const int head_idx = model_.joints[head_joint_id_].idx_v();
  v[head_idx + 0] = linear_velocity;
  v[head_idx + 3] = roll_rate;
  v[head_idx + 4] = pitch_rate;
  v[head_idx + 5] = yaw_rate;

  for (std::size_t joint = 0; joint < numJoints(); ++joint) {
    v[model_.joints[yaw_joint_ids_[joint]].idx_v()] =
      theta_dot[static_cast<int>(yawIndex(joint))];
    v[model_.joints[pitch_joint_ids_[joint]].idx_v()] =
      theta_dot[static_cast<int>(pitchIndex(joint))];
  }
  return v;
}

void AsrSdmKinematicModel::updateKinematics(const Eigen::VectorXd & q)
{
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
}

void AsrSdmKinematicModel::updateKinematics(const Eigen::VectorXd & q, const Eigen::VectorXd & v)
{
  pinocchio::forwardKinematics(model_, data_, q, v);
  pinocchio::updateFramePlacements(model_, data_);
}

Eigen::VectorXd AsrSdmKinematicModel::integrateConfiguration(
  const Eigen::VectorXd & q, const Eigen::VectorXd & v, double dt) const
{
  Eigen::VectorXd q_next = pinocchio::integrate(model_, q, dt * v);
  const double joint_limit = std::abs(params_.joint_limit);
  for (std::size_t joint = 0; joint < numJoints(); ++joint) {
    const int yaw_idx = model_.joints[yaw_joint_ids_[joint]].idx_q();
    const int pitch_idx = model_.joints[pitch_joint_ids_[joint]].idx_q();
    q_next[yaw_idx] = std::clamp(q_next[yaw_idx], -joint_limit, joint_limit);
    q_next[pitch_idx] = std::clamp(q_next[pitch_idx], -joint_limit, joint_limit);
  }
  return q_next;
}

void AsrSdmKinematicModel::fromConfiguration(
  const Eigen::VectorXd & q, Eigen::Vector3d & head_position,
  Eigen::Matrix3d & head_frame, JointVector & theta) const
{
  const int head_idx = model_.joints[head_joint_id_].idx_q();
  head_position = q.segment<3>(head_idx);
  Eigen::Quaterniond orientation(
    q[head_idx + 6], q[head_idx + 3], q[head_idx + 4], q[head_idx + 5]);
  orientation.normalize();
  head_frame = orientation.toRotationMatrix();

  theta.resize(static_cast<Eigen::Index>(numJointDofs()));
  for (std::size_t joint = 0; joint < numJoints(); ++joint) {
    theta[static_cast<int>(yawIndex(joint))] =
      q[model_.joints[yaw_joint_ids_[joint]].idx_q()];
    theta[static_cast<int>(pitchIndex(joint))] =
      q[model_.joints[pitch_joint_ids_[joint]].idx_q()];
  }
}

std::vector<Eigen::Vector3d> AsrSdmKinematicModel::computeBodyPoints() const
{
  std::vector<Eigen::Vector3d> points(numPoints());
  for (std::size_t point = 0; point < numPoints(); ++point) {
    points[point] = data_.oMf[body_point_frame_ids_[point]].translation();
  }
  return points;
}

std::vector<Eigen::Matrix3d> AsrSdmKinematicModel::computeLinkFrames() const
{
  std::vector<Eigen::Matrix3d> frames(numLinks());
  for (std::size_t link = 0; link < numLinks(); ++link) {
    frames[link] = data_.oMf[body_point_frame_ids_[link]].rotation();
  }
  return frames;
}

std::vector<Eigen::Vector3d> AsrSdmKinematicModel::computeLinkAxes() const
{
  std::vector<Eigen::Vector3d> axes(numLinks());
  for (std::size_t link = 0; link < numLinks(); ++link) {
    axes[link] = data_.oMf[body_point_frame_ids_[link]].rotation().col(0);
  }
  return axes;
}

Eigen::Vector3d AsrSdmKinematicModel::bodyPointVelocity(std::size_t point) const
{
  return pinocchio::getFrameVelocity(
    model_, data_, body_point_frame_ids_[point], pinocchio::LOCAL_WORLD_ALIGNED).linear();
}

AsrSdmKinematicModel::Matrix6xd AsrSdmKinematicModel::bodyPointJacobian(
  const Eigen::VectorXd & q, std::size_t point)
{
  Matrix6xd jacobian = Matrix6xd::Zero(6, model_.nv);
  pinocchio::computeJointJacobians(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
  pinocchio::getFrameJacobian(
    model_, data_, body_point_frame_ids_[point], pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
  return jacobian;
}

Eigen::MatrixXd AsrSdmKinematicModel::massMatrix(const Eigen::VectorXd & q)
{
  pinocchio::crba(model_, data_, q);
  data_.M.triangularView<Eigen::StrictlyLower>() =
    data_.M.transpose().triangularView<Eigen::StrictlyLower>();
  return data_.M;
}

Eigen::VectorXd AsrSdmKinematicModel::gravityTorque(const Eigen::VectorXd & q)
{
  return pinocchio::computeGeneralizedGravity(model_, data_, q);
}

}  // namespace amphix
