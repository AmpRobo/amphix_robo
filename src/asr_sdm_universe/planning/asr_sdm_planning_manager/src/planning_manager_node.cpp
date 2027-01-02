// Copyright (c) Amphibious Robotics.
// ROS 2 planning manager node.

#include <asr_sdm_planning_manager/backward.hpp>
#include <asr_sdm_log_collector/log_client.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <visualization_msgs/msg/marker.hpp>

#include <asr_sdm_planning_manager/planner_manager.h>
#include <asr_sdm_planning_manager/topo_replan_fsm.h>

#include <asr_sdm_esdf_map/raycast.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>
namespace backward
{
backward::SignalHandling sh;
}

namespace amphix
{

namespace
{

Eigen::Vector3d headingBodyX(double yaw, double pitch)
{
  return Eigen::Vector3d(
    std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), -std::sin(pitch));
}

constexpr double MIN_HEADING_SPEED = 0.02;

double wrapToPi(double angle)
{
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

bool headingFromVelocity(const Eigen::Vector3d & v, double & yaw, double & pitch)
{
  const double sxy2 = v(0) * v(0) + v(1) * v(1);
  const double v2 = sxy2 + v(2) * v(2);
  const double min_speed2 = MIN_HEADING_SPEED * MIN_HEADING_SPEED;
  if (sxy2 < min_speed2 || v2 < min_speed2) return false;

  yaw = std::atan2(v(1), v(0));
  pitch = std::atan2(-v(2), std::sqrt(sxy2));
  return true;
}

bool headingFromBodyX(const Eigen::Vector3d & dir, double & yaw, double & pitch)
{
  if (dir.squaredNorm() < 1.0e-12) return false;
  yaw = std::atan2(dir.y(), dir.x());
  pitch = std::atan2(-dir.z(), std::hypot(dir.x(), dir.y()));
  return true;
}

vector<Eigen::Vector3d> downsamplePolyline(const vector<Eigen::Vector3d> & path, double ds)
{
  if (path.size() <= 2 || ds <= 1.0e-6) return path;

  vector<Eigen::Vector3d> out;
  out.reserve(path.size());
  out.push_back(path.front());
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    if ((path[i] - out.back()).norm() >= ds) out.push_back(path[i]);
  }
  if ((path.back() - out.back()).squaredNorm() > 1.0e-12) {
    out.push_back(path.back());
  } else {
    out.back() = path.back();
  }
  return out;
}

/* The three leading and trailing control points of a uniform cubic B-spline
 * encode the position, velocity and acceleration at either end, and the
 * optimizer keeps them fixed. Changing the knot span from dt to new_dt alone
 * would scale those velocities by dt / new_dt, so they are recomputed for
 * new_dt from the boundary states the spline had at dt. */
void retimeBoundaryCtrlPts(Eigen::MatrixXd & ctrl_pts, double dt, double new_dt)
{
  const int n = static_cast<int>(ctrl_pts.rows());
  if (n < 6 || dt <= 0.0 || new_dt <= 0.0) return;

  for (const int first : {0, n - 3}) {
    const Eigen::RowVectorXd q0 = ctrl_pts.row(first);
    const Eigen::RowVectorXd q1 = ctrl_pts.row(first + 1);
    const Eigen::RowVectorXd q2 = ctrl_pts.row(first + 2);

    const Eigen::RowVectorXd p = (q0 + 4.0 * q1 + q2) / 6.0;
    const Eigen::RowVectorXd v = (q2 - q0) / (2.0 * dt);
    const Eigen::RowVectorXd a = (q0 - 2.0 * q1 + q2) / (dt * dt);

    const double dt2 = new_dt * new_dt;
    ctrl_pts.row(first) = p - new_dt * v + (dt2 / 3.0) * a;
    ctrl_pts.row(first + 1) = p - (dt2 / 6.0) * a;
    ctrl_pts.row(first + 2) = p + new_dt * v + (dt2 / 3.0) * a;
  }
}

double voxelResolution(const ESDFMap::Ptr & map)
{
  const double resolution = map->getResolution();
  if (!std::isfinite(resolution) || resolution <= 0.0) return 0.1;
  return resolution;
}

Eigen::Vector3d positionAt(fast_planner::NonUniformBspline & traj, double t)
{
  const Eigen::VectorXd point = traj.evaluateDeBoor(t);
  return Eigen::Vector3d(point(0), point(1), point(2));
}

double lengthOf(fast_planner::NonUniformBspline & traj)
{
  constexpr double kStep = 0.1;  // [s], 4 cm at max_vel
  double t0 = 0.0, t1 = 0.0;
  traj.getTimeSpan(t0, t1);
  const int steps = std::max(1, static_cast<int>(std::ceil((t1 - t0) / kStep)));
  double length = 0.0;
  Eigen::Vector3d last = positionAt(traj, t0);
  for (int i = 1; i <= steps; ++i) {
    const Eigen::Vector3d p = positionAt(traj, t0 + (t1 - t0) * i / steps);
    length += (p - last).norm();
    last = p;
  }
  return length;
}

double travelAlong(
  const Eigen::Vector3d & from, const Eigen::Vector3d & to, const Eigen::Vector3d & hit)
{
  const Eigen::Vector3d segment = to - from;
  const double length2 = segment.squaredNorm();
  if (length2 < 1.0e-12) return 0.0;
  const double ratio = std::clamp((hit - from).dot(segment) / length2, 0.0, 1.0);
  return ratio * std::sqrt(length2);
}

// True when some voxel on the straight segment is closer than clearance.
// Point samples miss that voxel whenever the step is longer than the chord
// cut through it, which for a corner graze is shorter than the map resolution.
bool segmentFirstViolation(
  const ESDFMap::Ptr & map, const Eigen::Vector3d & from, const Eigen::Vector3d & to,
  double clearance, double & travel, Eigen::Vector3d & hit)
{
  travel = 0.0;
  hit = from;
  if (map->getDistance(from) < clearance) return true;

  const double segment_length = (to - from).norm();
  if (segment_length < 1.0e-9) return false;

  const double resolution = voxelResolution(map);
  const Eigen::Vector3d origin = map->getOrigin();
  ::RayCaster caster;
  if (caster.setInput((from - origin) / resolution, (to - origin) / resolution)) {
    Eigen::Vector3d ray_pt;
    while (caster.step(ray_pt)) {
      const Eigen::Vector3i index(
        static_cast<int>(ray_pt(0)), static_cast<int>(ray_pt(1)), static_cast<int>(ray_pt(2)));
      if (map->getDistance(index) < clearance) {
        map->indexToPos(index, hit);
        travel = travelAlong(from, to, hit);
        if (travel < 1.0e-4 && (hit - from).norm() > 1.0e-3) {
          travel = std::min((hit - from).norm(), segment_length);
        }
        return true;
      }
    }
  }

  if (map->getDistance(to) < clearance) {
    hit = to;
    travel = segment_length;
    return true;
  }
  return false;
}

enum class SampleStatus { Finished, Stopped, Capped };

// Samples in time order. Consecutive points stay within one voxel of each
// other, and the curve stays within a quarter voxel of the chord, so a later
// voxel walk cannot step over an obstacle the trajectory enters.
template <typename Callback>
SampleStatus sampleTrajectoryForCollision(
  fast_planner::NonUniformBspline & traj, double t0, double t1, double resolution, int max_samples,
  Callback && callback)
{
  double t_min = 0.0;
  double t_max = 0.0;
  traj.getTimeSpan(t_min, t_max);
  t0 = std::clamp(t0, t_min, t_max);
  t1 = std::clamp(t1, t_min, t_max);

  const double max_step = std::max(resolution, 1.0e-3);
  const double max_chord_error = 0.25 * max_step;
  constexpr int kMaxDepth = 24;

  const Eigen::Vector3d start = positionAt(traj, t0);
  int samples = 1;
  SampleStatus status = SampleStatus::Finished;
  Eigen::Vector3d last = start;

  const auto emit = [&](double t, const Eigen::Vector3d & point) {
    if ((point - last).squaredNorm() <= 1.0e-16) return true;
    if (samples >= max_samples) {
      status = SampleStatus::Capped;
      return false;
    }
    ++samples;
    last = point;
    if (!callback(t, point)) {
      status = SampleStatus::Stopped;
      return false;
    }
    return true;
  };

  if (!callback(t0, start)) return SampleStatus::Stopped;
  if (!(t1 > t0 + 1.0e-9)) return SampleStatus::Finished;

  struct Piece
  {
    double t_begin;
    double t_end;
    Eigen::Vector3d p_begin;
    Eigen::Vector3d p_end;
    int depth;
  };

  std::vector<Piece> pending;
  pending.push_back(Piece{t0, t1, start, positionAt(traj, t1), 0});

  while (!pending.empty()) {
    const Piece piece = pending.back();
    pending.pop_back();

    const double t_mid = 0.5 * (piece.t_begin + piece.t_end);
    const Eigen::Vector3d mid = positionAt(traj, t_mid);
    const double step = (piece.p_end - piece.p_begin).norm();
    const double chord_error = (mid - 0.5 * (piece.p_begin + piece.p_end)).norm();
    if (
      (step > max_step || chord_error > max_chord_error) && piece.depth < kMaxDepth &&
      piece.t_end - piece.t_begin > 1.0e-7) {
      pending.push_back(Piece{t_mid, piece.t_end, mid, piece.p_end, piece.depth + 1});
      pending.push_back(Piece{piece.t_begin, t_mid, piece.p_begin, mid, piece.depth + 1});
      continue;
    }

    if (!emit(t_mid, mid) || !emit(piece.t_end, piece.p_end)) return status;
  }
  return status;
}

}  // namespace

// SECTION interfaces for setup and query

PlanningManager::PlanningManager()
{
}

PlanningManager::~PlanningManager()
{
  SPDLOG_INFO("des manager");
}

void PlanningManager::initPlanModules(const std::shared_ptr<rclcpp::Node> & nh)
{
  node_ = nh;

  /* read algorithm parameters */
  node_->declare_parameter("manager.max_vel", -1.0);
  node_->declare_parameter("manager.max_acc", -1.0);
  node_->declare_parameter("manager.max_jerk", -1.0);
  node_->declare_parameter("manager.dynamic_environment", -1);
  node_->declare_parameter("manager.clearance_threshold", -1.0);
  node_->declare_parameter("manager.local_segment_length", -1.0);
  node_->declare_parameter("manager.window_end_margin", 1.0);
  node_->declare_parameter("manager.max_window_extension", 3.0);
  node_->declare_parameter("manager.map_margin", 0.5);
  node_->declare_parameter("manager.control_points_distance", -1.0);
  node_->declare_parameter("manager.nonholonomic", false);
  node_->declare_parameter("manager.max_yaw_rate", 0.35);
  node_->declare_parameter("manager.max_pitch_rate", 0.35);
  node_->declare_parameter("manager.min_vel", 0.0);
  node_->declare_parameter("manager.max_time_lengthen_ratio", 1.5);
  pp_.max_vel_ = node_->get_parameter("manager.max_vel").as_double();
  pp_.max_acc_ = node_->get_parameter("manager.max_acc").as_double();
  pp_.max_jerk_ = node_->get_parameter("manager.max_jerk").as_double();
  pp_.dynamic_ = node_->get_parameter("manager.dynamic_environment").as_int();
  pp_.clearance_ = node_->get_parameter("manager.clearance_threshold").as_double();
  pp_.local_traj_len_ = node_->get_parameter("manager.local_segment_length").as_double();
  pp_.window_end_margin_ =
    std::max(0.0, node_->get_parameter("manager.window_end_margin").as_double());
  pp_.max_window_extension_ =
    std::max(0.0, node_->get_parameter("manager.max_window_extension").as_double());
  pp_.map_margin_ = std::max(0.0, node_->get_parameter("manager.map_margin").as_double());
  pp_.ctrl_pt_dist = node_->get_parameter("manager.control_points_distance").as_double();
  pp_.nonholonomic_ = node_->get_parameter("manager.nonholonomic").as_bool();
  pp_.max_yaw_rate_ = node_->get_parameter("manager.max_yaw_rate").as_double();
  pp_.max_pitch_rate_ = node_->get_parameter("manager.max_pitch_rate").as_double();
  pp_.min_vel_ = node_->get_parameter("manager.min_vel").as_double();
  pp_.max_time_lengthen_ratio_ =
    std::max(1.0, node_->get_parameter("manager.max_time_lengthen_ratio").as_double());

  node_->declare_parameter("manager.use_guidance_planner", false);
  node_->declare_parameter("manager.use_topo_path", false);
  node_->declare_parameter("manager.use_optimization", false);
  bool use_guidance_planner = node_->get_parameter("manager.use_guidance_planner").as_bool();
  bool use_topo_path = node_->get_parameter("manager.use_topo_path").as_bool();
  bool use_optimization = node_->get_parameter("manager.use_optimization").as_bool();

  local_data_.traj_id_ = 0;
  esdf_map_.reset(new ESDFMap);
  esdf_map_->initMap(node_);
  edt_environment_.reset(new EDTEnvironment);
  edt_environment_->setMap(esdf_map_);

  if (use_guidance_planner) {
    guidance_planner_.reset(new GuidancePlanner);
    guidance_planner_->setParam(node_);
    guidance_planner_->setEnvironment(edt_environment_);
    guidance_planner_->init();
  }

  if (use_optimization) {
    bspline_optimizers_.resize(10);
    for (int i = 0; i < 10; ++i) {
      bspline_optimizers_[i].reset(new BsplineOptimizer);
      bspline_optimizers_[i]->setParam(node_);
      bspline_optimizers_[i]->setEnvironment(edt_environment_);
    }

    node_->declare_parameter("manager.use_hermite_optimizer", false);
    use_hermite_optimizer_ = node_->get_parameter("manager.use_hermite_optimizer").as_bool();
    if (use_hermite_optimizer_) {
      hermite_params_ = HermiteOptimizer::Params::fromNode(node_);
      SPDLOG_INFO(
        "[Hermite]: topological candidates use the space-time Hermite optimizer, "
        "{} m knots, {} samples per segment",
        hermite_params_.seg_length, hermite_params_.samples_per_seg);
    }
  }

  if (use_topo_path) {
    topo_prm_.reset(new TopologyPRM);
    topo_prm_->setEnvironment(edt_environment_);
    topo_prm_->init(node_);
  }

  initBehaviorInterface();
  initBodyCheck();
}

void PlanningManager::initBodyCheck()
{
  body_check_ = node_->declare_parameter("body.check", false);
  if (!body_check_) return;

  body_model::BodyModelParams p;
  p.front_length = node_->declare_parameter("body.front_length", p.front_length);
  p.first_joint = node_->declare_parameter("body.first_joint", p.first_joint);
  p.yaw_to_pitch = node_->declare_parameter("body.yaw_to_pitch", p.yaw_to_pitch);
  p.joint_spacing = node_->declare_parameter("body.joint_spacing", p.joint_spacing);
  p.last_unit = node_->declare_parameter("body.last_unit", p.last_unit);
  p.control_link_length =
    node_->declare_parameter("body.control_link_length", p.control_link_length);
  p.control_damping = node_->declare_parameter("body.control_damping", p.control_damping);
  p.joint_limit = node_->declare_parameter("body.joint_limit", p.joint_limit);
  body_clearance_ = node_->declare_parameter("body.clearance", body_clearance_);
  body_stop_clearance_ = node_->declare_parameter("body.stop_clearance", body_stop_clearance_);
  joint_states_timeout_ =
    node_->declare_parameter("body.joint_states_timeout", joint_states_timeout_);
  joint_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  layout_sub_ = std::make_unique<RobotLayoutSubscription>(
    *node_, "/robot/robot_description",
    [this, p](const RobotLayout & layout) mutable {
      if (layout.numJoints() < 1) {
        SPDLOG_WARN("the robot has no joints: only the head is kept clear of the map");
        return;
      }
      p.num_joints = static_cast<int>(layout.numJoints());
      body_model_ = std::make_unique<body_model::BodyModel>(p);
      subscribeJointStates(layout.joint_names);
      SPDLOG_INFO(
        "the body is kept {:.2f} m from the inflated map, {} joints", body_clearance_,
        p.num_joints);
    },
    joint_group_);
  if (body_clearance_ >= pp_.clearance_ - 0.5 * voxelResolution(esdf_map_)) {
    SPDLOG_WARN(
      "body.clearance {:.2f} m is hardly less than manager.clearance_threshold {:.2f} m: the way of "
      "the head will not leave the body that much room everywhere",
      body_clearance_, pp_.clearance_);
  }
}

// names: yaw and pitch of each joint, from the head backwards.
void PlanningManager::subscribeJointStates(const std::vector<std::string> & names)
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = joint_group_;
  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/control/joint_states", 10,
    [this, names](const sensor_msgs::msg::JointState::SharedPtr msg) {
      body_model::JointAngles angles;
      for (const std::string & name : names) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), name);
        const size_t i = static_cast<size_t>(it - msg->name.begin());
        if (i >= msg->position.size()) return;  // of another part of the robot
        angles.push_back(msg->position[i]);
      }
      std::lock_guard<std::mutex> lock(joint_mutex_);
      joint_angles_ = std::move(angles);
      joint_angles_received_ = node_->now();
    },
    options);
}

void PlanningManager::initBehaviorInterface()
{
  use_behavior_planner_ = node_->declare_parameter("behavior.enable", false);
  if (!use_behavior_planner_) return;

  traj_clock_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions options;
  options.callback_group = traj_clock_group_;
  traj_clock_sub_ = node_->create_subscription<asr_sdm_planning_msgs::msg::TrajectoryClock>(
    "/planning/trajectory_clock", 1,
    [this](const asr_sdm_planning_msgs::msg::TrajectoryClock::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(traj_clock_mutex_);
      traj_clock_ = rclcpp::Time(msg->trajectory_time, node_->get_clock()->get_clock_type());
      traj_rate_ = msg->rate;
    },
    options);
  // Latched: a behavior planner started later still gets the current path.
  reference_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
    "/planning/reference_path", rclcpp::QoS(1).transient_local());

  corridor_limits_.half_width =
    node_->declare_parameter("behavior.detour.corridor_half_width", corridor_limits_.half_width);
  corridor_limits_.half_height =
    node_->declare_parameter("behavior.detour.corridor_half_height", corridor_limits_.half_height);
  corridor_limits_.clearance =
    node_->declare_parameter("behavior.detour.corridor_clearance", corridor_limits_.clearance);
  corridor_limits_.step = voxelResolution(esdf_map_);
  detour_limits_.max_heading_rate_ratio = node_->declare_parameter(
    "behavior.detour.max_heading_rate_ratio", detour_limits_.max_heading_rate_ratio);
  detour_limits_.max_length_ratio =
    node_->declare_parameter("behavior.detour.max_length_ratio", detour_limits_.max_length_ratio);
  detour_closed_time_ =
    node_->declare_parameter("behavior.detour.closed_time", detour_closed_time_);
  side_closed_until_.fill(rclcpp::Time(0, 0, node_->get_clock()->get_clock_type()));
  corridor_pub_ = node_->create_publisher<asr_sdm_planning_msgs::msg::ReferenceCorridor>(
    "/planning/reference_corridor", rclcpp::QoS(1));
  SPDLOG_INFO("speed set by the behavior planner, trajectories run on traj_server's clock");
}

rclcpp::Time PlanningManager::trajNow()
{
  if (use_behavior_planner_) {
    std::lock_guard<std::mutex> lock(traj_clock_mutex_);
    if (traj_clock_) return *traj_clock_;
  }
  return node_->now();
}

bool PlanningManager::trajClockReady()
{
  if (!use_behavior_planner_) return true;
  std::lock_guard<std::mutex> lock(traj_clock_mutex_);
  return traj_clock_.has_value();
}

double PlanningManager::executionRate(double speed)
{
  if (!use_behavior_planner_ || speed < 1.0e-6) return 1.0;
  double rate = 1.0;
  {
    std::lock_guard<std::mutex> lock(traj_clock_mutex_);
    rate = traj_rate_;
  }
  return std::clamp(rate, std::min(1.0, pp_.min_vel_ / speed), 1.0);
}

void PlanningManager::publishReferencePath(double start_t, bool detour)
{
  if (!reference_path_pub_) return;

  constexpr double kSpacing = 0.1;  // [m]
  constexpr double kTimeStep = 0.05;  // [s], 2 cm at max_vel
  nav_msgs::msg::Path path;
  path.header.stamp = node_->now();
  path.header.frame_id = "world";

  // At its own pace the trajectory is at p at time t. The behavior planner reads
  // from these stamps how fast it can go: it may slow the trajectory down, but
  // traj_server never runs it faster.
  const rclcpp::Time stamp = path.header.stamp;
  const double first_t = start_t;
  const auto append = [&path, stamp, first_t](const Eigen::Vector3d & p, double t) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.header.stamp = stamp + rclcpp::Duration::from_seconds(t - first_t);
    pose.pose.position.x = p(0);
    pose.pose.position.y = p(1);
    pose.pose.position.z = p(2);
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  };

  const double end_t = global_data_.global_duration_;
  // At its very start the local segment still reads as the global polynomial,
  // which is not where the robot is when it was already on a detour.
  start_t += 1.0e-6;
  Eigen::Vector3d last = global_data_.getPosition(start_t);
  append(last, start_t);
  for (double t = start_t + kTimeStep; t < end_t; t += kTimeStep) {
    const Eigen::Vector3d p = global_data_.getPosition(t);
    if ((p - last).norm() < kSpacing) continue;
    append(p, t);
    last = p;
  }
  append(global_data_.getPosition(end_t), end_t);

  vector<Eigen::Vector3d> points;
  points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    points.emplace_back(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
  }
  reference_line_ = ReferenceLine(points);
  if (!detour) nominal_line_ = reference_line_;

  reference_stamp_ = path.header.stamp;
  reference_path_pub_->publish(path);
  publishCorridor(points.front());
}

void PlanningManager::publishCorridor(const Eigen::Vector3d & position)
{
  if (!corridor_pub_ || !reference_line_.valid()) return;

  constexpr double kSpacing = 0.25;  // [m]
  constexpr double kLength = 10.0;   // [m]
  asr_sdm_planning_msgs::msg::ReferenceCorridor msg;
  msg.header.stamp = node_->now();
  msg.header.frame_id = "world";
  msg.path_stamp = reference_stamp_;
  msg.start = reference_line_.project(position).s;
  msg.spacing = kSpacing;

  // Without an update of the map nothing is known to be free.
  const MapBox box = mapBox();
  const auto known = [&box](const Eigen::Vector3d & p) { return box.contains(p); };
  const auto distance = [this](const Eigen::Vector3d & p) { return esdf_map_->getDistance(p); };
  for (double s = msg.start; box.valid && s <= msg.start + kLength; s += kSpacing) {
    if (s > reference_line_.length() || !known(reference_line_.positionAt(s))) break;
    const CorridorSample sample =
      corridorAt(reference_line_, nominal_line_, s, corridor_limits_, distance, known);
    msg.left.push_back(static_cast<float>(sample.left));
    msg.right.push_back(static_cast<float>(sample.right));
    msg.up.push_back(static_cast<float>(sample.up));
    msg.down.push_back(static_cast<float>(sample.down));
    msg.nominal_left.push_back(static_cast<float>(sample.nominal_left));
    msg.nominal_up.push_back(static_cast<float>(sample.nominal_up));
  }

  const rclcpp::Time now = node_->now();
  for (size_t side = 0; side < side_closed_until_.size(); ++side) {
    if (side_closed_until_[side] > now) msg.closed_sides |= static_cast<uint16_t>(1U << side);
  }
  corridor_pub_->publish(msg);
}

void PlanningManager::setGlobalWaypoints(vector<Eigen::Vector3d> & waypoints)
{
  plan_data_.global_waypoints_ = waypoints;
}

void PlanningManager::resetPlan()
{
  plan_data_.clearTopoPaths();
  plan_data_.global_waypoints_.clear();
  plan_data_.path_yaw_.clear();
  plan_data_.path_pitch_.clear();
  global_data_.local_traj_.clear();
  global_data_.global_duration_ = 0.0;
  global_data_.local_start_time_ = -1.0;
  global_data_.local_end_time_ = -1.0;
  local_data_.duration_ = 0.0;
  goal_heading_.setZero();
  start_vel_plan_.setZero();
  start_acc_plan_.setZero();
  start_yaw_.setZero();
  start_pitch_.setZero();
  keep_outs_.clear();
  reference_line_ = ReferenceLine();
  nominal_line_ = ReferenceLine();
}

void PlanningManager::setGoalHeading(const Eigen::Vector3d & heading)
{
  goal_heading_ = heading.squaredNorm() > 1.0e-12 ? heading.normalized() : Eigen::Vector3d::Zero();
}

void PlanningManager::setStartMotion(
  const Eigen::Vector3d & start_vel, const Eigen::Vector3d & start_acc,
  const Eigen::Vector3d & start_yaw, const Eigen::Vector3d & start_pitch)
{
  start_yaw_ = start_yaw;
  start_pitch_ = start_pitch;

  const Eigen::Vector3d dir = headingBodyX(start_yaw(0), start_pitch(0));
  if (pp_.nonholonomic_ && dir.squaredNorm() > 1.0e-12) {
    const Eigen::Vector3d heading = dir.normalized();
    double speed = start_vel.norm();
    if (speed < pp_.min_vel_) speed = pp_.min_vel_;
    start_vel_plan_ = speed * heading;
    start_acc_plan_ = start_acc.dot(heading) * heading;
    SPDLOG_INFO(
      "nonholonomic start: yaw={:.3f} pitch={:.3f} speed={:.3f}", start_yaw(0), start_pitch(0),
      start_vel_plan_.norm());
  } else {
    start_vel_plan_ = start_vel;
    start_acc_plan_ = start_acc;
  }
}

bool PlanningManager::checkTrajCollision(double & distance)
{
  // 0.02 s sampling skips any obstacle the trajectory crosses between samples.
  // At the speeds a folded spline actually reaches, that gap is many voxels.
  constexpr int kMaxSamples = 4096;

  double t_now = (trajNow() - local_data_.start_time_).seconds();
  if (t_now < 0.0) t_now = 0.0;
  if (t_now >= local_data_.duration_) return true;

  double tm = 0.0;
  double tmp = 0.0;
  local_data_.position_traj_.getTimeSpan(tm, tmp);
  const double t0 = tm + t_now;
  const double t1 = tm + local_data_.duration_;
  const Eigen::Vector3d cur_pt = positionAt(local_data_.position_traj_, t0);
  // Beyond the ESDF update box the distances are stale or missing. What lies
  // there is checked once the box has moved over it.
  const MapBox box = mapBox();

  double arc = 0.0;
  Eigen::Vector3d prev = cur_pt;
  bool have_prev = false;
  bool collision = false;

  const SampleStatus status = sampleTrajectoryForCollision(
    local_data_.position_traj_, t0, t1, voxelResolution(esdf_map_), kMaxSamples,
    [&](double /*t*/, const Eigen::Vector3d & pt) {
      if (have_prev) {
        double travel = 0.0;
        Eigen::Vector3d hit;
        if (segmentFirstViolation(esdf_map_, prev, pt, pp_.clearance_, travel, hit)) {
          distance = arc + travel;
          collision = true;
          return false;
        }
        arc += (pt - prev).norm();
      } else if (esdf_map_->getDistance(pt) < pp_.clearance_) {
        distance = 0.0;
        collision = true;
        return false;
      }

      have_prev = true;
      const bool inside_horizon = (pt - cur_pt).norm() < pp_.local_traj_len_;
      prev = pt;
      return inside_horizon && box.contains(pt);
    });

  if (status == SampleStatus::Capped) {
    SPDLOG_WARN("trajectory collision check capped at {} samples", kMaxSamples);
    distance = arc;
    return false;
  }
  return !collision;
}

// !SECTION

// SECTION topological replanning

namespace
{
bool planningAborted(const std::function<bool()> & aborted)
{
  return static_cast<bool>(aborted) && aborted();
}
}  // namespace

bool PlanningManager::planGlobalTraj(
  const Eigen::Vector3d & start_pos, const std::function<bool()> & aborted)
{
  if (planningAborted(aborted)) return false;

  // Clear any previous topological search results before building a new global reference.
  plan_data_.clearTopoPaths();

  // Guidance planner (3D Dubins) supplies the global polyline when it is enabled
  // and finds a feasible curve; otherwise densify the configured waypoints.
  // Min-snap then fits that polyline and the first local segment is truncated
  // from it.
  vector<Eigen::Vector3d> points;
  const bool guidance = buildGuidanceGlobalWaypoints(start_pos, points, aborted);
  if (planningAborted(aborted)) return false;
  if (!guidance) {
    points = buildGlobalWaypoints(start_pos);
  }
  if (planningAborted(aborted)) return false;
  PolynomialTraj global_traj = fitGlobalMinSnapTraj(points);
  if (planningAborted(aborted)) return false;
  auto time_now = trajNow();
  global_data_.setGlobalTraj(global_traj, time_now);

  initLocalTrajFromGlobal(time_now);
  updateTrajInfo();
  keep_outs_.clear();
  publishReferencePath(0.0);
  return true;
}

bool PlanningManager::buildGuidanceGlobalWaypoints(
  const Eigen::Vector3d & start_pos, vector<Eigen::Vector3d> & points,
  const std::function<bool()> & aborted)
{
  points.clear();
  if (!guidance_planner_) return false;

  const vector<Eigen::Vector3d> & anchors = plan_data_.global_waypoints_;
  if (anchors.empty()) {
    SPDLOG_WARN("no global waypoints!");
    return false;
  }

  double yaw = start_yaw_(0);
  double pitch = start_pitch_(0);
  Eigen::Vector3d curr = start_pos;
  // sample_ds is for collision checking; min-snap needs a coarser polyline so
  // segment times stay around dist / max_vel instead of hitting the 1 s floor.
  const double ds = std::max(1.0, pp_.ctrl_pt_dist);
  int sample_count = 1;
  double path_length = 0.0;
  points.push_back(curr);

  for (size_t i = 0; i < anchors.size(); ++i) {
    if (planningAborted(aborted)) {
      points.clear();
      return false;
    }
    const Eigen::Vector3d & goal = anchors[i];
    if ((goal - curr).norm() < 1.0e-3) continue;

    double end_yaw = yaw;
    double end_pitch = pitch;
    const bool last = (i + 1 == anchors.size());
    if (last) {
      if (!headingFromBodyX(goal_heading_, end_yaw, end_pitch)) {
        headingFromBodyX(goal - curr, end_yaw, end_pitch);
      }
    } else if (!headingFromBodyX(anchors[i + 1] - goal, end_yaw, end_pitch)) {
      headingFromBodyX(goal - curr, end_yaw, end_pitch);
    }

    const int status = guidance_planner_->search(curr, yaw, pitch, goal, end_yaw, end_pitch);
    if (planningAborted(aborted)) {
      points.clear();
      return false;
    }
    if (status != GuidancePlanner::REACH_END) {
      SPDLOG_WARN(
        "guidance planner failed between ({:.2f},{:.2f},{:.2f}) and ({:.2f},{:.2f},{:.2f})",
        curr.x(), curr.y(), curr.z(), goal.x(), goal.y(), goal.z());
      points.clear();
      return false;
    }

    const vector<Eigen::Vector3d> seg = guidance_planner_->getPath();
    const vector<double> yaw_seg = guidance_planner_->getYawPath();
    const vector<double> pitch_seg = guidance_planner_->getPitchPath();
    if (seg.size() < 2 || yaw_seg.size() != seg.size() || pitch_seg.size() != seg.size()) {
      SPDLOG_WARN("guidance planner returned an empty curve");
      points.clear();
      return false;
    }

    const vector<Eigen::Vector3d> sparse = downsamplePolyline(seg, ds);
    const size_t before = points.size();
    if ((sparse.front() - points.back()).squaredNorm() < 1.0e-12) {
      points.insert(points.end(), sparse.begin() + 1, sparse.end());
    } else {
      points.insert(points.end(), sparse.begin(), sparse.end());
    }
    if (points.size() == before) {
      points.push_back(goal);
    } else {
      points.back() = goal;
    }

    curr = goal;
    yaw = yaw_seg.back();
    pitch = pitch_seg.back();
    sample_count += static_cast<int>(seg.size()) - 1;
    path_length += guidance_planner_->getPathLength();
  }

  if (points.size() == 2) {
    points.insert(points.begin() + 1, 0.5 * (points[0] + points[1]));
  }
  if (points.size() < 3) {
    points.clear();
    return false;
  }

  SPDLOG_INFO(
    "guidance global path: {} samples -> {} waypoints, length {:.2f} m", sample_count,
    static_cast<int>(points.size()), path_length);
  return true;
}

vector<Eigen::Vector3d> PlanningManager::buildGlobalWaypoints(const Eigen::Vector3d & start_pos)
{
  // Start from configured global waypoints and prepend the current start position.
  vector<Eigen::Vector3d> points = plan_data_.global_waypoints_;
  if (points.size() == 0) SPDLOG_WARN("no global waypoints!");

  points.insert(points.begin(), start_pos);

  if (pp_.nonholonomic_) insertNonholonomicStartArc(points);

  // Insert intermediate points when consecutive waypoints are farther than dist_thresh.
  vector<Eigen::Vector3d> inter_points;
  const double dist_thresh = 4.0;
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    inter_points.push_back(points.at(i));
    double dist = (points.at(i + 1) - points.at(i)).norm();

    if (dist > dist_thresh) {
      int id_num = floor(dist / dist_thresh) + 1;

      for (int j = 1; j < id_num; ++j) {
        Eigen::Vector3d inter_pt =
          points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
        inter_points.push_back(inter_pt);
      }
    }
  }

  inter_points.push_back(points.back());
  // minSnapTraj needs at least 3 waypoints; insert a midpoint if only two remain.
  if (inter_points.size() == 2) {
    Eigen::Vector3d mid = (inter_points[0] + inter_points[1]) * 0.5;
    inter_points.insert(inter_points.begin() + 1, mid);
  }

  return inter_points;
}

void PlanningManager::insertNonholonomicStartArc(vector<Eigen::Vector3d> & points)
{
  if (points.size() < 2) return;

  const Eigen::Vector3d start = points.front();
  const Eigen::Vector3d goal = points[1];
  Eigen::Vector3d heading = headingBodyX(start_yaw_(0), start_pitch_(0));
  if (heading.squaredNorm() < 1.0e-12) return;
  heading.normalize();

  const Eigen::Vector3d to_goal = goal - start;
  const double dist = to_goal.norm();
  if (dist < 1.0e-3) return;
  const Eigen::Vector3d goal_dir = to_goal / dist;

  const double ang = std::acos(std::max(-1.0, std::min(1.0, heading.dot(goal_dir))));
  if (ang < 0.15) return;

  const double omega = std::max(1.0e-3, std::min(pp_.max_yaw_rate_, pp_.max_pitch_rate_));
  const double radius = std::max(pp_.max_vel_, pp_.min_vel_) / omega;
  const double arc_len = std::min(ang * radius, 0.5 * dist);
  if (arc_len < 0.5) return;
  const double alpha = arc_len / radius;

  Eigen::Vector3d axis = heading.cross(goal_dir);
  if (axis.squaredNorm() < 1.0e-12) {
    axis = heading.cross(Eigen::Vector3d::UnitZ());
    if (axis.squaredNorm() < 1.0e-12) axis = heading.cross(Eigen::Vector3d::UnitY());
  }
  axis.normalize();
  const Eigen::Vector3d radial = axis.cross(heading);

  const int n = std::max(1, static_cast<int>(std::lround(arc_len / 4.0)));
  vector<Eigen::Vector3d> arc;
  arc.reserve(static_cast<size_t>(n));
  for (int k = 1; k <= n; ++k) {
    const double theta = alpha * static_cast<double>(k) / static_cast<double>(n);
    const Eigen::Vector3d pt =
      start + radius * (heading * std::sin(theta) + radial * (1.0 - std::cos(theta)));
    if ((pt - goal).norm() < 0.5) break;
    arc.push_back(pt);
  }
  if (arc.empty()) return;

  points.insert(points.begin() + 1, arc.begin(), arc.end());
  SPDLOG_INFO(
    "nonholonomic start arc: heading error {:.1f} deg, {} seed waypoints, radius {:.2f} m",
    ang * 180.0 / M_PI, static_cast<int>(arc.size()), radius);
}

PolynomialTraj PlanningManager::fitGlobalMinSnapTraj(const vector<Eigen::Vector3d> & points)
{
  // Convert waypoints to a position matrix and allocate segment times by distance / max_vel.
  int pt_num = static_cast<int>(points.size());
  Eigen::MatrixXd pos(pt_num, 3);
  for (int i = 0; i < pt_num; ++i) pos.row(i) = points[i];

  Eigen::Vector3d zero(0, 0, 0);
  const double max_vel = std::max(pp_.max_vel_, 1.0e-6);
  Eigen::VectorXd time(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i) {
    time(i) = (pos.row(i + 1) - pos.row(i)).norm() / max_vel;
  }

  // Slow down the first and last segments for smoother start/stop.
  time(0) *= 2.0;
  time(time.rows() - 1) *= 2.0;

  // Floor every segment, not only the first and last. Quintic min-snap
  // coefficients scale as 1/T^k; a near-zero middle duration produces
  // km/s velocities that fold a local radius window into tens of km of
  // arc and OOM the dense B-spline fit.
  for (int i = 0; i < time.rows(); ++i) {
    time(i) = std::max(1.0, time(i));
  }

  const Eigen::Vector3d start_vel = pp_.nonholonomic_ ? start_vel_plan_ : zero;
  const Eigen::Vector3d start_acc = pp_.nonholonomic_ ? start_acc_plan_ : zero;

  // A zero terminal velocity leaves the tangent at the goal with no direction,
  // and the heading is read straight off that tangent, so the robot arrives
  // facing whichever way the fit happened to curl in from. minSnapTraj imposes
  // the terminal velocity as an equality constraint, so any nonzero speed pins
  // the direction exactly; keep it small enough that the robot still stops.
  constexpr double MIN_ARRIVAL_SPEED = 1.0e-2;
  const Eigen::Vector3d end_vel = goal_heading_.squaredNorm() > 1.0e-12
                                    ? std::max(pp_.min_vel_, MIN_ARRIVAL_SPEED) * goal_heading_
                                    : zero;

  return minSnapTraj(pos, start_vel, end_vel, start_acc, zero, time);
}

void PlanningManager::initLocalTrajFromGlobal(const rclcpp::Time & time_now)
{
  // Truncate a local B-spline segment from the global polynomial for immediate execution.
  double dt, duration;
  Eigen::MatrixXd ctrl_pts = reparamLocalTraj(0.0, pp_.local_traj_len_, dt, duration);
  fast_planner::NonUniformBspline bspline(ctrl_pts, 3, dt);

  global_data_.setLocalTraj(bspline, 0.0, duration, 0.0);
  local_data_.position_traj_ = bspline;
  local_data_.start_time_ = time_now;
  SPDLOG_INFO("global trajectory generated.");
}

bool PlanningManager::topoReplan(bool collide, const std::function<bool()> & aborted)
{
  if (planningAborted(aborted)) return false;

  rclcpp::Time t1, t2;

  /* truncate a new local segment for replanning */
  rclcpp::Time time_now = trajNow();
  double t_now = (time_now - global_data_.global_start_time_).seconds();
  double local_traj_dt, local_traj_duration;
  double time_inc = 0.0;

  Eigen::MatrixXd ctrl_pts =
    reparamLocalTraj(t_now, pp_.local_traj_len_, local_traj_dt, local_traj_duration);
  fast_planner::NonUniformBspline init_traj(ctrl_pts, 3, local_traj_dt);

  if (!collide) {  // simply truncate the segment and do nothing
    if (planningAborted(aborted)) return false;
    // refineTraj(init_traj, time_inc);
    extendWindowToLocalEnd(t_now, init_traj, local_traj_dt, local_traj_duration);
    local_data_.position_traj_ = init_traj;
    global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + time_inc + t_now, time_inc);

  } else {
    extendWindowPastCollision(t_now, init_traj, local_traj_dt, local_traj_duration);
    plan_data_.initial_local_segment_ = init_traj;
    vector<Eigen::Vector3d> colli_start, colli_end, start_pts, end_pts;
    findCollisionRange(colli_start, colli_end, start_pts, end_pts);

    if (planningAborted(aborted)) return false;

    if (colli_start.empty()) {
      // The collision that triggered this replan is no longer in the window,
      // e.g. the ESDF changed since the check. Nothing to go around.
      SPDLOG_WARN("No collision inside the window, keeping the cut.");
      local_data_.position_traj_ = init_traj;
      global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + t_now, 0.0);

    } else if (colli_start.size() == 1 && colli_end.size() == 0) {
      SPDLOG_WARN("Init traj ends in obstacle, no replanning.");
      local_data_.position_traj_ = init_traj;
      global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + t_now, 0.0);

    } else {
      fast_planner::NonUniformBspline best_traj;

      // local segment is in collision, call topological replanning
      /* search topological distinctive paths */
      SPDLOG_INFO("[Topo]: ---------");
      plan_data_.clearTopoPaths();
      list<GraphNode::Ptr> graph;
      vector<vector<Eigen::Vector3d>> raw_paths, filtered_paths, select_paths;
      topo_prm_->findTopoPaths(
        colli_start.front(), colli_end.back(), start_pts, end_pts, graph, raw_paths, filtered_paths,
        select_paths);

      if (planningAborted(aborted)) return false;
      if (select_paths.size() == 0) {
        SPDLOG_WARN("No path.");
        return false;
      }
      plan_data_.addTopoPaths(graph, raw_paths, filtered_paths, select_paths);
      dropOldKeepOuts(t_now);

      /* optimize trajectory using different topo paths */
      SPDLOG_INFO("[Optimize]: ---------");
      t1 = node_->now();

      plan_data_.topo_traj_pos1_.resize(select_paths.size());
      plan_data_.topo_traj_pos2_.resize(select_paths.size());
      vector<thread> optimize_threads;
      for (size_t i = 0; i < select_paths.size(); ++i) {
        optimize_threads.emplace_back(
          &PlanningManager::optimizeTopoBspline, this, t_now, local_traj_duration, select_paths[i],
          int(i), 1.0);
        // optimizeTopoBspline(t_now, local_traj_duration,
        // select_paths[i], origin_len, i);
      }
      for (size_t i = 0; i < select_paths.size(); ++i) optimize_threads[i].join();

      if (planningAborted(aborted)) return false;

      double t_opt = (node_->now() - t1).seconds();
      SPDLOG_INFO("[planner]: optimization time: {}", t_opt);
      const int best_id = selectBestTraj(best_traj);
      SPDLOG_INFO(
        "[planner]: candidate {} of {} selected", best_id, static_cast<int>(select_paths.size()));
      // refineTraj(best_traj, time_inc);
      // optimizeTopoBspline may have stretched the candidate past the window
      // duration; the global trajectory after it has to be delayed to match.
      time_inc = best_traj.getTimeSum() - local_traj_duration;
      SPDLOG_INFO(
        "[planner]: window duration {:.2f} s, candidate {:.2f} s, time increase {:.2f} s",
        local_traj_duration, best_traj.getTimeSum(), time_inc);

      local_data_.position_traj_ = best_traj;
      global_data_.setLocalTraj(
        local_data_.position_traj_, t_now, local_traj_duration + time_inc + t_now, time_inc);
      // The other branches cut the trajectory again without changing its shape.
      publishReferencePath(t_now);
    }
  }
  // Not before there is a new trajectory: the one kept without it, for instance
  // when there is no path, would start over from its beginning.
  local_data_.start_time_ = time_now;
  updateTrajInfo();
  return true;
}

std::optional<body_model::JointAngles> PlanningManager::jointAngles()
{
  if (!body_check_) return std::nullopt;
  // With angles there is a body_model_, too: the joint states are subscribed to after it.
  std::lock_guard<std::mutex> lock(joint_mutex_);
  const bool known =
    joint_angles_ && (node_->now() - joint_angles_received_).seconds() <= joint_states_timeout_;
  if (!known && !joint_angles_missing_) {
    SPDLOG_WARN("no joint angles: only the head is kept clear of the map, not the body");
  }
  joint_angles_missing_ = !known;
  return known ? joint_angles_ : std::nullopt;
}

std::vector<BodyConflict> PlanningManager::bodyConflictsOn(
  fast_planner::NonUniformBspline & traj, double t0, bool to_goal, double clearance,
  const body_model::JointAngles & angles, vector<Eigen::Vector3d> & way)
{
  constexpr double kSpacing = 0.05;   // [m]
  constexpr double kTimeStep = 0.05;  // [s], 2 cm at max_vel
  constexpr double kFixedEnd = 1.0;   // [m]
  double t_min = 0.0, t_max = 0.0;
  traj.getTimeSpan(t_min, t_max);
  t0 = std::clamp(t0, t_min, t_max);

  way.clear();
  way.push_back(positionAt(traj, t0));
  Eigen::Vector3d last = way.front();
  double left = kSpacing;  // [m] to the next point of way
  const int steps = std::max(1, static_cast<int>(std::ceil((t_max - t0) / kTimeStep)));
  for (int i = 1; i <= steps; ++i) {
    const Eigen::Vector3d next = positionAt(traj, t0 + (t_max - t0) * i / steps);
    double length = (next - last).norm();
    while (length >= left && length > 1.0e-9) {
      last += left / length * (next - last);
      way.push_back(last);
      length -= left;
      left = kSpacing;
    }
    left -= length;
    last = next;
  }
  if (way.size() < 2) return {};

  const body_model::PredictedBody body =
    body_model_->predict(way, 0.0, kSpacing, way[1] - way[0], angles);
  const MapBox box = mapBox();
  return bodyConflicts(
    body, clearance, body.end() - (to_goal ? 0.0 : kFixedEnd),
    [this](const Eigen::Vector3d & p) { return distanceBetweenVoxels(p); },
    [&box](const Eigen::Vector3d & p) { return box.contains(p); });
}

double PlanningManager::distanceBetweenVoxels(const Eigen::Vector3d & p) const
{
  constexpr double kFar = 0.6;  // [m] where it does not matter
  double distance = esdf_map_->getDistance(p);
  if (distance > kFar) return distance;
  Eigen::Vector3d gradient;
  edt_environment_->evaluateEDTWithGrad(p, -1.0, distance, gradient);
  return distance;
}

std::vector<BodyConflict> PlanningManager::checkBodyCollision(double clearance)
{
  const std::optional<body_model::JointAngles> angles = jointAngles();
  if (!angles || local_data_.duration_ <= 0.0) return {};
  const double t_now = std::max((trajNow() - local_data_.start_time_).seconds(), 0.0);
  if (t_now >= local_data_.duration_) return {};
  double tm = 0.0, tmp = 0.0;
  local_data_.position_traj_.getTimeSpan(tm, tmp);
  vector<Eigen::Vector3d> way;
  return bodyConflictsOn(
    local_data_.position_traj_, tm + t_now, global_data_.localTrajReachTarget(), clearance, *angles,
    way);
}

std::string PlanningManager::optimizeAlong(
  double t_now, double duration, const vector<Eigen::Vector3d> & guide, double start_rate,
  double body_enough, fast_planner::NonUniformBspline & traj)
{
  constexpr int kAttempts = 4;
  constexpr double kSpare = 0.03;  // [m] the optimizer does not keep quite clear of a sphere
  const bool to_goal = t_now + duration > global_data_.global_duration_ - 1.0e-3;
  const double guide_length = ReferenceLine(guide).length();
  plan_data_.clearTopoPaths();
  plan_data_.topo_traj_pos1_.resize(1);
  plan_data_.topo_traj_pos2_.resize(1);
  body_room_.clear();
  std::string problem;
  double most_room = body_enough;
  bool enough = false;  // traj leaves the body more room than that, though not all it should have
  for (int attempt = 0; attempt < kAttempts; ++attempt) {
    optimizeTopoBspline(t_now, duration, guide, 0, start_rate);
    fast_planner::NonUniformBspline candidate = plan_data_.topo_traj_pos2_[0];
    if (attempt == 0) traj = candidate;

    DetourMeasures measures;
    measures.keep_out_clearance = keepOutClearance(candidate);
    measures.collides = !clearOfObstacles(candidate, pp_.clearance_);
    measures.heading_rate_ratio = headingRateRatio(candidate);
    measures.length = lengthOf(candidate);
    measures.guide_length = guide_length;
    problem = detourProblem(measures, detour_limits_);
    if (!problem.empty()) break;

    const std::optional<body_model::JointAngles> angles = jointAngles();
    double t0 = 0.0, t1 = 0.0;
    candidate.getTimeSpan(t0, t1);
    vector<Eigen::Vector3d> way;
    std::vector<BodyConflict> conflicts;
    if (angles) {
      conflicts = bodyConflictsOn(candidate, t0, to_goal, body_clearance_, *angles, way);
    }
    if (conflicts.empty()) {
      traj = candidate;
      break;
    }
    const double room = closestOf(conflicts);
    problem = "brings the body to " + std::to_string(room) + " m from the inflated map";
    if (room >= most_room) {
      most_room = room;
      enough = true;
      traj = candidate;
    }
    for (const BodyConflict & conflict : conflicts) {
      body_room_.push_back(pushAway(
        conflict, way, body_clearance_ - conflict.distance + kSpare, hermite_params_.dist0,
        [this](const Eigen::Vector3d & p) { return distanceBetweenVoxels(p); }));
    }
  }
  body_room_.clear();
  if (!problem.empty() && enough) {
    SPDLOG_WARN("[Body]: the body comes to {:.2f} m from the inflated map", most_room);
    problem.clear();
  }
  return problem;
}

void PlanningManager::followAhead(
  const fast_planner::NonUniformBspline & traj, const rclcpp::Time & time_now, double t_now,
  double t_end)
{
  local_data_.start_time_ = time_now;
  local_data_.position_traj_ = traj;
  const double time_inc = local_data_.position_traj_.getTimeSum() - (t_end - t_now);
  global_data_.setLocalTraj(local_data_.position_traj_, t_now, t_end + time_inc, time_inc);
  updateTrajInfo();
  publishReferencePath(t_now, true);
}

bool PlanningManager::makeRoomForBody(
  double start_rate, const std::function<bool()> & aborted)
{
  if (global_data_.local_traj_.empty()) return false;
  const rclcpp::Time time_now = trajNow();
  const double t_now = (time_now - global_data_.global_start_time_).seconds();
  const double t_end = std::min(global_data_.local_end_time_, global_data_.global_duration_);
  constexpr double kGuideStep = 0.5;  // [s]
  if (t_end - t_now < 2.0 * kGuideStep) return false;
  vector<Eigen::Vector3d> guide;
  for (double t = t_now + 1.0e-6; t < t_end - 0.5 * kGuideStep; t += kGuideStep) {
    guide.push_back(global_data_.getPosition(t));
  }
  guide.push_back(global_data_.getPosition(t_end));

  dropOldKeepOuts(t_now);
  const std::vector<BodyConflict> conflicts = checkBodyCollision(body_clearance_);
  if (conflicts.empty()) return false;
  const double before = closestOf(conflicts);
  constexpr double kWorthIt = 0.01;  // [m]
  fast_planner::NonUniformBspline traj;
  const std::string problem = optimizeAlong(
    t_now, t_end - t_now, guide, start_rate, before + kWorthIt, traj);
  if (planningAborted(aborted)) return false;
  if (!problem.empty()) {
    SPDLOG_WARN(
      "[Body]: no room made {:.1f} m from here, where the body comes to {:.2f} m from the inflated "
      "map: the trajectory {}",
      conflicts.front().travel, before, problem);
    return false;
  }
  followAhead(traj, time_now, t_now, t_end);
  SPDLOG_INFO(
    "[Body]: trajectory moved aside {:.1f} m from here, the body would have come to {:.2f} m from "
    "the inflated map",
    conflicts.front().travel, before);
  return true;
}

bool PlanningManager::planDetour(
  const asr_sdm_planning_msgs::msg::DetourOption & request, double start_rate,
  const std::function<bool()> & aborted)
{
  if (
    request.side == 0 || request.side >= side_closed_until_.size() || request.guide.size() < 2 ||
    request.keep_out.size() != request.keep_out_radius.size() ||
    request.keep_out.size() != request.keep_out_until.size() ||
    global_data_.local_traj_.empty()) {
    SPDLOG_WARN("[Detour]: ignoring a malformed request");
    return false;
  }
  const auto toEigen = [](const geometry_msgs::msg::Point & p) {
    return Eigen::Vector3d(p.x, p.y, p.z);
  };
  const auto refuse = [&](const std::string & reason) {
    side_closed_until_[request.side] =
      node_->now() + rclcpp::Duration::from_seconds(detour_closed_time_);
    SPDLOG_WARN(
      "[Detour]: side {} refused: {}; keeping the trajectory", static_cast<int>(request.side),
      reason);
    return false;
  };

  const rclcpp::Time time_now = trajNow();
  const double t_now = (time_now - global_data_.global_start_time_).seconds();
  const double global_end = global_data_.global_duration_;

  /* where the detour is back on the current trajectory */
  constexpr double kTimeStep = 0.1;
  const Eigen::Vector3d rejoin = toEigen(request.guide.back());
  double t_join = t_now;
  double join_distance = std::numeric_limits<double>::infinity();
  for (double t = t_now + kTimeStep; t < global_end; t += kTimeStep) {
    const double d = (global_data_.getPosition(t) - rejoin).norm();
    if (d < join_distance) {
      join_distance = d;
      t_join = t;
    } else if (join_distance < 0.2 && d > join_distance + 0.5) {
      break;  // past it; the path may come by here again
    }
  }
  if (join_distance > 0.5) return refuse("it does not rejoin the trajectory");

  /* Past the end of the local segment the trajectory falls back to the global
   * one. Ending earlier would drop the rest of a detour around an obstacle. */
  const double t_end = std::min(std::max(t_join, global_data_.local_end_time_), global_end);
  const double duration = t_end - t_now;

  vector<Eigen::Vector3d> guide;
  const Eigen::Vector3d start = global_data_.getPosition(t_now + 1.0e-6);
  guide.push_back(start);
  size_t first = 0;
  for (size_t i = 1; i < request.guide.size(); ++i) {
    if (
      (toEigen(request.guide[i]) - start).norm() < (toEigen(request.guide[first]) - start).norm())
      first = i;
  }
  for (size_t i = first + 1; i < request.guide.size(); ++i) {
    guide.push_back(toEigen(request.guide[i]));
  }
  for (double t = t_join + 0.5; t < t_end; t += 0.5) guide.push_back(global_data_.getPosition(t));
  guide.push_back(global_data_.getPosition(t_end));

  const vector<KeepOut> previous = keep_outs_;
  keep_outs_.clear();
  for (size_t i = 0; i < request.keep_out.size(); ++i) {
    keep_outs_.push_back(
      KeepOut{
        toEigen(request.keep_out[i]), request.keep_out_radius[i], request.keep_out_margin,
        rclcpp::Time(request.keep_out_until[i]).seconds()});
  }

  fast_planner::NonUniformBspline traj;
  // Rather a body that passes an obstacle closely than one that is run into.
  const std::string problem = optimizeAlong(t_now, duration, guide, start_rate, 0.0, traj);
  if (planningAborted(aborted) || !problem.empty()) {
    keep_outs_ = previous;
    return problem.empty() ? false : refuse(problem);
  }

  followAhead(traj, time_now, t_now, t_end);
  SPDLOG_INFO(
    "[Detour]: side {}, {:.2f} m aside, {:.2f} m beyond the keep-out distance, heading rate ratio "
    "{:.2f}, start rate {:.2f}, {:.2f} s instead of {:.2f} s",
    static_cast<int>(request.side), request.offset, keepOutClearance(traj), headingRateRatio(traj),
    start_rate, traj.getTimeSum(), duration);
  return true;
}

void PlanningManager::dropOldKeepOuts(double t_now)
{
  const Eigen::Vector3d position = global_data_.getPosition(t_now + 1.0e-6);
  const Eigen::Vector3d velocity = global_data_.getVelocity(t_now + 1.0e-6);
  // The agents keep to the time of the clock, also while the trajectory is held back.
  const double now = node_->now().seconds();
  keep_outs_.erase(
    std::remove_if(
      keep_outs_.begin(), keep_outs_.end(),
      [&](const KeepOut & k) { return !stillKeptOut(k, position, velocity, now); }),
    keep_outs_.end());
}

bool PlanningManager::clearOfObstacles(
  fast_planner::NonUniformBspline & traj, double clearance) const
{
  constexpr int kMaxSamples = 4096;
  double t0 = 0.0, t1 = 0.0;
  traj.getTimeSpan(t0, t1);
  const MapBox box = mapBox();
  Eigen::Vector3d prev = Eigen::Vector3d::Zero();
  bool have_prev = false;
  bool clear = true;
  const SampleStatus status = sampleTrajectoryForCollision(
    traj, t0, t1, voxelResolution(esdf_map_), kMaxSamples,
    [&](double /*t*/, const Eigen::Vector3d & pt) {
      if (!box.contains(pt)) {
        have_prev = false;
        return true;
      }
      double travel = 0.0;
      Eigen::Vector3d hit;
      clear = !segmentFirstViolation(esdf_map_, have_prev ? prev : pt, pt, clearance, travel, hit);
      prev = pt;
      have_prev = true;
      return clear;
    });
  return clear && status != SampleStatus::Capped;
}

double PlanningManager::keepOutClearance(fast_planner::NonUniformBspline & traj) const
{
  double clearance = std::numeric_limits<double>::infinity();
  if (keep_outs_.empty()) return clearance;
  double t0 = 0.0, t1 = 0.0;
  traj.getTimeSpan(t0, t1);
  const int steps = std::max(1, static_cast<int>(std::ceil((t1 - t0) / 0.05)));
  for (int i = 0; i <= steps; ++i) {
    const Eigen::Vector3d p = positionAt(traj, t0 + (t1 - t0) * i / steps);
    for (const KeepOut & k : keep_outs_) {
      clearance = std::min(clearance, (p - k.center).norm() - k.radius);
    }
  }
  return clearance;
}

/* Pick the candidate of least time and jerk (see candidate_rating.hpp). The
 * optimizer weighs clearance against the rest, so a candidate may still collide
 * or come too close to an agent: those come after the ones without such a
 * problem. The candidates share their index with
 * plan_data_.topo_select_paths_ and are searched in place rather than sorted. */
int PlanningManager::selectBestTraj(fast_planner::NonUniformBspline & traj)
{
  vector<fast_planner::NonUniformBspline> & trajs = plan_data_.topo_traj_pos2_;

  const std::optional<body_model::JointAngles> angles = jointAngles();
  const auto bodyTouches = [&](fast_planner::NonUniformBspline & candidate) {
    if (!angles) return false;
    double t0 = 0.0, t1 = 0.0;
    candidate.getTimeSpan(t0, t1);
    vector<Eigen::Vector3d> way;
    return !bodyConflictsOn(candidate, t0, false, body_clearance_, *angles, way).empty();
  };
  vector<CandidateRating> ratings;
  for (size_t i = 0; i < trajs.size(); ++i) {
    CandidateRating rating;
    rating.problem = !clearOfObstacles(trajs[i], pp_.clearance_) ? CandidateProblem::CollidesWithMap
                     : bodyTouches(trajs[i])            ? CandidateProblem::BodyTooCloseToMap
                     : keepOutClearance(trajs[i]) < 0.0 ? CandidateProblem::TooCloseToAgent
                                                        : CandidateProblem::None;
    rating.duration = trajs[i].getTimeSum();
    rating.jerk = trajs[i].getJerk();
    rating.heading_rate_ratio = headingRateRatio(trajs[i]);
    SPDLOG_INFO(
      "[planner]: candidate {}: problem {}, {:.2f} s, jerk {:.4f}, heading rate ratio {:.2f}, "
      "cost {:.2f}",
      i, static_cast<int>(rating.problem), rating.duration, rating.jerk, rating.heading_rate_ratio,
      candidateCost(rating, hermite_params_.w_time, hermite_params_.w_smooth));
    ratings.push_back(rating);
  }
  const size_t best = bestCandidate(ratings, hermite_params_.w_time, hermite_params_.w_smooth);
  if (ratings[best].problem == CandidateProblem::CollidesWithMap) {
    SPDLOG_WARN("[Topo]: every candidate collides with the map");
  }

  traj = trajs[best];
  plan_data_.best_topo_idx_ = static_cast<int>(best);
  return plan_data_.best_topo_idx_;
}

/* On a nonholonomic robot the heading is not an independent degree of freedom,
 * so the yaw and pitch limits are optimized together with the position. */
int PlanningManager::localCostFunction() const
{
  return pp_.nonholonomic_ ? BsplineOptimizer::NONHOLONOMIC_PHASE : BsplineOptimizer::NORMAL_PHASE;
}

/* Phase 1 only pulls the polygon onto the detour; the heading limits are left to
 * phase 2, which adds them on top of clearance and feasibility. */
int PlanningManager::topoGuideCostFunction() const
{
  return BsplineOptimizer::GUIDE_PHASE;
}

double PlanningManager::headingRateRatio(fast_planner::NonUniformBspline & pos) const
{
  if (!pp_.nonholonomic_) return 1.0;

  fast_planner::NonUniformBspline vel = pos.getDerivative();
  double tm = 0.0, tmp = 0.0;
  vel.getTimeSpan(tm, tmp);
  const double dt = std::max(1.0e-3, pos.getInterval());

  double last_yaw = 0.0, last_pitch = 0.0;
  bool have_heading = false;
  double ratio = 1.0;

  for (double t = tm; t <= tmp + 1.0e-9; t += dt) {
    const Eigen::VectorXd v = vel.evaluateDeBoor(t);
    if (v.size() < 3) continue;
    double yaw = 0.0, pitch = 0.0;
    if (!headingFromVelocity(Eigen::Vector3d(v.head<3>()), yaw, pitch)) continue;

    if (have_heading) {
      const double yaw_rate = std::fabs(wrapToPi(yaw - last_yaw)) / dt;
      const double pitch_rate = std::fabs(pitch - last_pitch) / dt;
      if (pp_.max_yaw_rate_ > 0.0) ratio = std::max(ratio, yaw_rate / pp_.max_yaw_rate_);
      if (pp_.max_pitch_rate_ > 0.0) ratio = std::max(ratio, pitch_rate / pp_.max_pitch_rate_);
    }

    last_yaw = yaw;
    last_pitch = pitch;
    have_heading = true;
  }

  return ratio;
}

void PlanningManager::refineTraj(fast_planner::NonUniformBspline & best_traj, double & time_inc)
{
  rclcpp::Time t1 = node_->now();
  time_inc = 0.0;
  double dt, t_inc;

  best_traj.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
  double ratio = best_traj.checkRatio();
  if (pp_.nonholonomic_) ratio = std::max(ratio, headingRateRatio(best_traj));
  SPDLOG_INFO("ratio: {}", ratio);

  Eigen::MatrixXd ctrl_pts;
  reparamBspline(best_traj, ratio, ctrl_pts, dt, t_inc);
  time_inc += t_inc;

  /* Refinement reallocates time (vel / acc / heading rate) and trims the
   * clearance; which way to go around an obstacle was already decided by the
   * topological candidate. */
  ctrl_pts = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_pts, dt, localCostFunction(), 1, 1);
  best_traj = fast_planner::NonUniformBspline(ctrl_pts, 3, dt);
  SPDLOG_WARN(
    "[Refine]: cost {} seconds, time change is: {}", (node_->now() - t1).seconds(), time_inc);
}

void PlanningManager::updateTrajInfo()
{
  local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
  local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_ = local_data_.position_traj_.getTimeSum();
  local_data_.traj_id_ += 1;
}

void PlanningManager::reparamBspline(
  fast_planner::NonUniformBspline & bspline, double ratio, Eigen::MatrixXd & ctrl_pts, double & dt,
  double & time_inc)
{
  double time_origin = bspline.getTimeSum();
  int seg_num = bspline.getControlPoint().rows() - 3;
  // double length = bspline.getLength(0.1);
  // int seg_num = ceil(length / pp_.ctrl_pt_dist);

  /* checkRatio() / headingRateRatio() report how far the segment exceeds the
   * velocity, acceleration and heading-rate limits, so only lengthening
   * restores feasibility. A ratio below one says the segment is already
   * feasible, and shrinking it there would push the robot past the speed the
   * global trajectory asked for and undo the deliberately slow first and last
   * global segments. The upper bound matters because lengthenTime() leaves the
   * leading and trailing knot spans untouched, so the larger the stretch the
   * less a single-interval refit can represent the result. */
  ratio = std::max(1.0, std::min(pp_.max_time_lengthen_ratio_, ratio));
  bspline.lengthenTime(ratio);
  double duration = bspline.getTimeSum();
  dt = duration / double(seg_num);
  time_inc = duration - time_origin;

  vector<Eigen::Vector3d> point_set;
  point_set.reserve(static_cast<size_t>(seg_num) + 1);
  for (int i = 0; i <= seg_num; ++i) {
    point_set.push_back(bspline.evaluateDeBoorT(static_cast<double>(i) * dt));
  }
  fast_planner::NonUniformBspline::parameterizeToBspline(
    dt, point_set, plan_data_.local_start_end_derivative_, ctrl_pts);
  // ROS_WARN("prev: %d, new: %d", prev_num, ctrl_pts.rows());
}

void PlanningManager::optimizeTopoBspline(
  double start_t, double duration, vector<Eigen::Vector3d> guide_path, int traj_id,
  double start_rate)
{
  if (
    use_hermite_optimizer_ &&
    optimizeTopoHermite(start_t, duration, guide_path, traj_id, start_rate)) {
    return;
  }

  rclcpp::Time t1;
  double tm1, tm2, tm3;

  t1 = node_->now();

  // parameterize B-spline according to the length of guide path
  const double guide_len = topo_prm_->pathLength(guide_path);
  int seg_num = guide_len / pp_.ctrl_pt_dist;
  Eigen::MatrixXd ctrl_pts;
  double dt;

  ctrl_pts = reparamLocalTraj(start_t, duration, seg_num, dt);
  // A detour is longer than the blocked window it replaces but inherits that
  // window's duration, so heading rates start far above the hinge saturation
  // knee. Stretch the knot span (capped) so the yaw / pitch terms can still
  // shape the corner instead of sitting at cost ≈ 1 with a vanishing gradient.
  // The fixed boundary points are retimed so the segment still leaves the
  // current trajectory and joins the global one at their speed.
  if (pp_.nonholonomic_ && duration > 1.0e-6 && pp_.max_vel_ > 1.0e-6) {
    const double stretch =
      std::min(pp_.max_time_lengthen_ratio_, std::max(1.0, guide_len / (pp_.max_vel_ * duration)));
    retimeBoundaryCtrlPts(ctrl_pts, dt, dt * stretch);
    dt *= stretch;
  }
  // std::cout << "ctrl pt num: " << ctrl_pts.rows() << std::endl;

  // discretize the guide path and align it with B-spline control points
  vector<Eigen::Vector3d> guide_pt;
  guide_pt = topo_prm_->pathToGuidePts(guide_path, int(ctrl_pts.rows()) - 2);

  guide_pt.pop_back();
  guide_pt.pop_back();
  guide_pt.erase(guide_pt.begin(), guide_pt.begin() + 2);

  // std::cout << "guide pt num: " << guide_pt.size() << std::endl;
  if (int(guide_pt.size()) != int(ctrl_pts.rows()) - 6) {
    SPDLOG_WARN("what guide");
  }

  tm1 = (node_->now() - t1).seconds();
  t1 = node_->now();

  // first phase, path-guided optimization

  bspline_optimizers_[traj_id]->setGuidePath(guide_pt);
  Eigen::MatrixXd opt_ctrl_pts1 = bspline_optimizers_[traj_id]->BsplineOptimizeTraj(
    ctrl_pts, dt, topoGuideCostFunction(), 0, 1);

  plan_data_.topo_traj_pos1_[traj_id] = fast_planner::NonUniformBspline(opt_ctrl_pts1, 3, dt);

  tm2 = (node_->now() - t1).seconds();
  t1 = node_->now();

  // second phase, normal optimization

  Eigen::MatrixXd opt_ctrl_pts2 =
    bspline_optimizers_[traj_id]->BsplineOptimizeTraj(opt_ctrl_pts1, dt, localCostFunction(), 1, 1);

  plan_data_.topo_traj_pos2_[traj_id] = fast_planner::NonUniformBspline(opt_ctrl_pts2, 3, dt);

  tm3 = (node_->now() - t1).seconds();
  SPDLOG_INFO("optimization {} cost {}, {}, {} seconds.", traj_id, tm1, tm2, tm3);
}

/* Runs on one thread per topological candidate, like optimizeTopoBspline, so it
 * only reads shared state and writes its own candidate slot. */
bool PlanningManager::optimizeTopoHermite(
  double start_t, double duration, const vector<Eigen::Vector3d> & guide_path, int traj_id,
  double start_rate)
{
  /* The window keeps the state the robot has at start_t and the state the
   * global trajectory has where the window ends. Both are knot states of the
   * Hermite spline, so they are imposed exactly rather than encoded in three
   * control points each, and the durations in between are free. */
  HermiteKnot start, end;
  start.p = global_data_.getPosition(start_t);
  start.v = start_rate * global_data_.getVelocity(start_t);
  start.a = start_rate * start_rate * global_data_.getAcceleration(start_t);
  end.p = global_data_.getPosition(start_t + duration);
  end.v = global_data_.getVelocity(start_t + duration);
  end.a = global_data_.getAcceleration(start_t + duration);

  vector<Eigen::Vector3d> guide;
  const QuinticHermiteTraj init = HermiteOptimizer::initialGuess(
    guide_path, start, end, hermite_params_.seg_length,
    hermite_params_.init_speed_ratio * pp_.max_vel_, &guide);
  if (!init.valid()) {
    SPDLOG_WARN("[Hermite]: candidate {} has no valid initial guess, using B-spline", traj_id);
    return false;
  }

  HermiteOptimizer optimizer(hermite_params_);
  optimizer.setGuidePoints(guide);
  const EDTEnvironment::Ptr env = edt_environment_;
  /* Most samples are far from every obstacle, where the clearance hinge is
   * zero. The voxel holding pos is one corner of its interpolation cell and the
   * other corners are within res * sqrt(3) of it, so when that one voxel already
   * clears dist0 by that much, so does the interpolated distance: skip the
   * eight-voxel lookup and report no gradient. The bound needs neighbouring
   * voxels to differ by no more than their spacing. That holds inside the ESDF
   * update range; at its edge the field can jump by metres, and the full lookup
   * is no better there. The distance queries are most of a cost evaluation. */
  const double far_dist = hermite_params_.dist0 + std::sqrt(3.0) * env->esdf_map_->getResolution();
  /* Agents of a detour count as obstacles whose clearance hinge starts at their
   * keep-out radius plus margin. */
  const double dist0 = hermite_params_.dist0;
  vector<KeepOut> keep_outs = keep_outs_;
  keep_outs.insert(keep_outs.end(), body_room_.begin(), body_room_.end());
  optimizer.setDistanceFunction(
    [env, far_dist, dist0, keep_outs](
      const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) {
      const double coarse = env->esdf_map_->getDistance(pos);
      if (coarse > far_dist) {
        dist = coarse;
        grad.setZero();
      } else {
        env->evaluateEDTWithGrad(pos, -1.0, dist, grad);
      }
      for (const KeepOut & k : keep_outs) {
        const Eigen::Vector3d away = pos - k.center;
        const double d = away.norm() - k.radius - k.margin + dist0;
        if (!std::isfinite(dist) || d < dist) {
          dist = d;
          grad = away;  // the optimizer normalizes it
        }
      }
      return std::isfinite(dist);
    });

  QuinticHermiteTraj result;
  if (!optimizer.optimize(init, result)) {
    SPDLOG_WARN("[Hermite]: candidate {} failed to optimize, using B-spline", traj_id);
    return false;
  }

  plan_data_.topo_traj_pos1_[traj_id] = hermiteToBspline(init);
  plan_data_.topo_traj_pos2_[traj_id] = hermiteToBspline(result);

  const HermiteOptimizer::Report & r = optimizer.report();
  SPDLOG_INFO(
    "[Hermite]: candidate {}: {} segments, {} iterations ({} restarts, status {}), {:.1f} ms, "
    "duration {:.2f} -> {:.2f} s "
    "(window {:.2f} s), cost {:.3f} -> {:.3f} [time {:.3f} smooth {:.3f} dist {:.3f} vel {:.3f} "
    "acc {:.3f} yaw {:.3f} pitch {:.3f} min_vel {:.3f}]",
    traj_id, result.segmentNum(), r.iterations, r.restarts, r.solver_status, 1e3 * r.solve_time,
    init.totalTime(),
    result.totalTime(), duration, r.initial_cost, r.final_cost, r.terms.time, r.terms.smooth,
    r.terms.dist, r.terms.vel, r.terms.acc, r.terms.yaw_rate, r.terms.pitch_rate, r.terms.min_vel);
  return true;
}

fast_planner::NonUniformBspline PlanningManager::hermiteToBspline(
  const QuinticHermiteTraj & traj) const
{
  /* parameterizeToBspline refuses more than 128 samples */
  constexpr int kMaxSegments = 120;
  const double spacing = std::max(pp_.ctrl_pt_dist, 1.0e-3);
  const int seg_num =
    std::clamp(static_cast<int>(std::ceil(traj.length() / spacing)), 3, kMaxSegments);
  const double dt = traj.totalTime() / static_cast<double>(seg_num);

  vector<Eigen::Vector3d> points;
  points.reserve(static_cast<size_t>(seg_num) + 1);
  for (int i = 0; i <= seg_num; ++i) points.push_back(traj.position(static_cast<double>(i) * dt));

  const vector<Eigen::Vector3d> derivatives = {
    traj.startState().v, traj.endState().v, traj.startState().a, traj.endState().a};

  Eigen::MatrixXd ctrl_pts;
  fast_planner::NonUniformBspline::parameterizeToBspline(dt, points, derivatives, ctrl_pts);
  return fast_planner::NonUniformBspline(ctrl_pts, 3, dt);
}

Eigen::MatrixXd PlanningManager::reparamLocalTraj(
  double start_t, double radius, double & dt, double & duration)
{
  /* get the sample points local traj within radius */

  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByRadius(
    start_t, radius, pp_.ctrl_pt_dist, point_set, start_end_derivative, dt, duration);

  /* parameterization of B-spline */

  Eigen::MatrixXd ctrl_pts;
  fast_planner::NonUniformBspline::parameterizeToBspline(
    dt, point_set, start_end_derivative, ctrl_pts);
  plan_data_.local_start_end_derivative_ = start_end_derivative;
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

/* Unlike the overload above, this one runs on one thread per topological
 * candidate, so it must not publish into plan_data_. It would be writing the
 * boundary derivatives of the very window the caller already recorded through
 * the other overload, since only seg_num differs between the candidates. */
Eigen::MatrixXd PlanningManager::reparamLocalTraj(
  double start_t, double duration, int seg_num, double & dt)
{
  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByDuration(start_t, duration, seg_num, point_set, start_end_derivative, dt);

  /* parameterization of B-spline */
  Eigen::MatrixXd ctrl_pts;
  fast_planner::NonUniformBspline::parameterizeToBspline(
    dt, point_set, start_end_derivative, ctrl_pts);
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

void PlanningManager::findCollisionRange(
  vector<Eigen::Vector3d> & colli_start, vector<Eigen::Vector3d> & colli_end,
  vector<Eigen::Vector3d> & start_pts, vector<Eigen::Vector3d> & end_pts)
{
  double t_m = 0.0;
  double t_mp = 0.0;
  fast_planner::NonUniformBspline * initial_traj = &plan_data_.initial_local_segment_;
  initial_traj->getTimeSpan(t_m, t_mp);

  /* find range of collision */
  constexpr int kMaxSamples = 20000;
  double t_s = -1.0;
  double t_e = t_mp;
  bool last_safe = true;
  bool have_prev = false;
  Eigen::Vector3d prev_pt = Eigen::Vector3d::Zero();
  double prev_t = t_m;

  const SampleStatus status = sampleTrajectoryForCollision(
    *initial_traj, t_m, t_mp, voxelResolution(esdf_map_), kMaxSamples,
    [&](double tc, const Eigen::Vector3d & ptc) {
      const bool safe = esdf_map_->getDistance(ptc) >= topo_prm_->clearance_;
      if (have_prev && last_safe && safe) {
        double travel = 0.0;
        Eigen::Vector3d hit;
        if (segmentFirstViolation(esdf_map_, prev_pt, ptc, topo_prm_->clearance_, travel, hit)) {
          colli_start.push_back(prev_pt);
          colli_end.push_back(ptc);
          if (t_s < 0.0) t_s = prev_t;
          t_e = tc;
        }
      } else if (last_safe && !safe) {
        colli_start.push_back(have_prev ? prev_pt : ptc);
        if (t_s < 0.0) t_s = have_prev ? prev_t : tc;
      } else if (!last_safe && safe) {
        colli_end.push_back(ptc);
        t_e = tc;
      }

      last_safe = safe;
      prev_pt = ptc;
      prev_t = tc;
      have_prev = true;
      return true;
    });
  if (status == SampleStatus::Capped) {
    SPDLOG_WARN("collision range sampling capped at {} points", kMaxSamples);
  }

  if (colli_start.size() == 0) return;

  if (colli_start.size() == 1 && colli_end.size() == 0) return;

  if (t_s < t_m) t_s = t_m;
  if (t_e > t_mp) t_e = t_mp;

  /* find start and end safe segment */
  const auto appendSpan = [&](double t_from, double t_to, vector<Eigen::Vector3d> & pts) {
    if (t_to - t_from < 1.0e-4) {
      pts.push_back(initial_traj->evaluateDeBoor(t_to));
      return;
    }
    const double interval = std::max(initial_traj->getInterval(), 1.0e-6);
    const int seg_num = std::max(1, static_cast<int>(std::ceil((t_to - t_from) / interval)));
    const double dt = (t_to - t_from) / static_cast<double>(seg_num);
    for (double tc = t_from; tc <= t_to + 1.0e-4; tc += dt) {
      pts.push_back(initial_traj->evaluateDeBoor(tc));
    }
  };

  appendSpan(t_m, t_s, start_pts);
  appendSpan(t_e, t_mp, end_pts);
}

double PlanningManager::safeTailLength(fast_planner::NonUniformBspline & traj)
{
  double t_m = 0.0;
  double t_mp = 0.0;
  traj.getTimeSpan(t_m, t_mp);

  constexpr int kMaxSamples = 20000;
  std::vector<Eigen::Vector3d> samples;
  const SampleStatus status = sampleTrajectoryForCollision(
    traj, t_m, t_mp, voxelResolution(esdf_map_), kMaxSamples,
    [&](double /*t*/, const Eigen::Vector3d & point) {
      samples.push_back(point);
      return true;
    });
  if (status == SampleStatus::Capped || samples.empty()) {
    SPDLOG_WARN("safe-tail collision check was capped; treating the window end as blocked");
    return 0.0;
  }
  if (samples.size() == 1) {
    return esdf_map_->getDistance(samples.front()) < topo_prm_->clearance_
             ? 0.0
             : std::numeric_limits<double>::infinity();
  }

  // Walk from the end so the first hit is the obstacle closest to the tail.
  double length = 0.0;
  for (int i = static_cast<int>(samples.size()) - 2; i >= 0; --i) {
    double travel = 0.0;
    Eigen::Vector3d hit;
    if (segmentFirstViolation(
          esdf_map_, samples[static_cast<size_t>(i + 1)], samples[static_cast<size_t>(i)],
          topo_prm_->clearance_, travel, hit)) {
      return length + travel;
    }
    length += (samples[static_cast<size_t>(i)] - samples[static_cast<size_t>(i + 1)]).norm();
  }
  return std::numeric_limits<double>::infinity();
}

PlanningManager::MapBox PlanningManager::mapBox() const
{
  MapBox box;
  Eigen::Vector2d lo, hi;
  if (!esdf_map_->getLocalUpdateBox(lo, hi)) return box;
  box.valid = true;
  box.min = lo + Eigen::Vector2d::Constant(pp_.map_margin_);
  box.max = hi - Eigen::Vector2d::Constant(pp_.map_margin_);
  return box;
}

/* The last order control points of the window are pinned to the global
 * trajectory and get no clearance cost, so every topo candidate keeps a
 * collision that ends there. Grow the window until it leaves the obstacle
 * window_end_margin behind, stopping at the goal or the extension cap. */
void PlanningManager::extendWindowPastCollision(
  double start_t, fast_planner::NonUniformBspline & traj, double & dt, double & duration)
{
  constexpr double kRadiusStep = 0.5;
  const double max_radius = pp_.local_traj_len_ + pp_.max_window_extension_;

  const double tail0 = safeTailLength(traj);
  double tail = tail0;
  double radius = pp_.local_traj_len_;
  while (tail < pp_.window_end_margin_ && radius < max_radius - 1e-6 &&
         start_t + duration < global_data_.global_duration_ - 1e-3) {
    radius = std::min(max_radius, radius + kRadiusStep);
    Eigen::MatrixXd ctrl_pts = reparamLocalTraj(start_t, radius, dt, duration);
    traj = fast_planner::NonUniformBspline(ctrl_pts, 3, dt);
    tail = safeTailLength(traj);
  }

  if (radius <= pp_.local_traj_len_) return;
  if (tail < pp_.window_end_margin_) {
    SPDLOG_WARN(
      "[Topo]: collision {:.2f} m before window end, still {:.2f} m after extending radius "
      "{:.1f} -> {:.1f} m",
      tail0, tail, pp_.local_traj_len_, radius);
  } else {
    SPDLOG_INFO(
      "[Topo]: collision {:.2f} m before window end, radius {:.1f} -> {:.1f} m, now {:.2f} m",
      tail0, pp_.local_traj_len_, radius, tail);
  }
}

/* Only one local segment is kept, and past its end the reference falls back to
 * the global trajectory. A detour planned over a grown window can reach beyond
 * a plain local_traj_len_ cut, and dropping its tail would send the next cut
 * back onto the global path through the obstacle it went around. */
void PlanningManager::extendWindowToLocalEnd(
  double start_t, fast_planner::NonUniformBspline & traj, double & dt, double & duration)
{
  constexpr double kRadiusStep = 0.5;
  const double max_radius = pp_.local_traj_len_ + pp_.max_window_extension_;
  const double local_end = global_data_.local_end_time_;

  double radius = pp_.local_traj_len_;
  while (start_t + duration < local_end - 1e-3 && radius < max_radius - 1e-6 &&
         start_t + duration < global_data_.global_duration_ - 1e-3) {
    radius = std::min(max_radius, radius + kRadiusStep);
    Eigen::MatrixXd ctrl_pts = reparamLocalTraj(start_t, radius, dt, duration);
    traj = fast_planner::NonUniformBspline(ctrl_pts, 3, dt);
  }

  if (radius <= pp_.local_traj_len_) return;
  if (start_t + duration < local_end - 1e-3) {
    SPDLOG_WARN(
      "[planner]: window radius {:.1f} -> {:.1f} m still ends {:.2f} s before the last local "
      "segment",
      pp_.local_traj_len_, radius, local_end - start_t - duration);
  } else {
    SPDLOG_INFO(
      "[planner]: window radius {:.1f} -> {:.1f} m to cover the last local segment",
      pp_.local_traj_len_, radius);
  }
}

// !SECTION

bool PlanningManager::tangentAtTime(double t, double dt, Eigen::Vector3d & dir)
{
  constexpr double MIN_TANGENT = 1.0e-4;

  dir = local_data_.velocity_traj_.evaluateDeBoorT(t);
  if (dir.norm() > MIN_TANGENT) return true;

  // The segment starts and ends at rest, where the velocity carries no
  // direction; fall back to the chord spanning one heading sample.
  auto & pos = local_data_.position_traj_;
  const double duration = pos.getTimeSum();
  const double t0 = max(0.0, min(t, duration - dt));
  dir = pos.evaluateDeBoorT(min(duration, t0 + dt)) - pos.evaluateDeBoorT(t0);

  return dir.norm() > MIN_TANGENT;
}

fast_planner::NonUniformBspline PlanningManager::fitAngleBspline(
  const vector<Eigen::Vector3d> & waypts, const vector<int> & waypt_idx,
  const Eigen::Vector3d & start_state, const Eigen::Vector3d & end_state, double dt,
  int optimizer_id)
{
  const int seg_num = static_cast<int>(waypts.size());

  Eigen::MatrixXd ctrl_pts(seg_num + 3, 1);
  ctrl_pts.setZero();

  // Boundary states become the three leading and trailing control points, which
  // the solver holds fixed.
  Eigen::Matrix3d states2pts;
  states2pts << 1.0, -dt, (1 / 3.0) * dt * dt, 1.0, 0.0, -(1 / 6.0) * dt * dt, 1.0, dt,
    (1 / 3.0) * dt * dt;
  ctrl_pts.block(0, 0, 3, 1) = states2pts * start_state;
  ctrl_pts.block(seg_num, 0, 3, 1) = states2pts * end_state;

  bspline_optimizers_[optimizer_id]->setWaypoints(waypts, waypt_idx);
  const int cost_func = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::WAYPOINTS;
  ctrl_pts = bspline_optimizers_[optimizer_id]->BsplineOptimizeTraj(ctrl_pts, dt, cost_func, 1, 1);

  fast_planner::NonUniformBspline traj;
  traj.setUniformBspline(ctrl_pts, 3, dt);
  return traj;
}

/* Yaw and pitch are no longer planned as free degrees of freedom: a
 * nonholonomic robot points where it moves, so both angles are read off the
 * tangent of the position trajectory. How fast that tangent may turn is bounded
 * by the nonholonomic terms of the position cost function, which is what makes
 * the resulting heading trackable. */
void PlanningManager::planHeading(
  const Eigen::Vector3d & start_yaw, const Eigen::Vector3d & start_pitch)
{
  auto t1 = node_->now();

  const double duration = local_data_.position_traj_.getTimeSum();
  double dt_yaw = 0.3;
  int seg_num = ceil(duration / dt_yaw);
  dt_yaw = duration / seg_num;

  vector<Eigen::Vector3d> yaw_waypts, pitch_waypts;
  vector<int> waypt_idx;
  double last_yaw = start_yaw(0);
  double last_pitch = start_pitch(0);

  for (int i = 0; i < seg_num; ++i) {
    double yaw = last_yaw;
    double pitch = last_pitch;

    Eigen::Vector3d dir;
    if (tangentAtTime(i * dt_yaw, dt_yaw, dir)) {
      yaw = atan2(dir(1), dir(0));
      calcNextYaw(last_yaw, yaw);
      pitch = atan2(-dir(2), dir.head<2>().norm());
    }

    yaw_waypts.push_back(Eigen::Vector3d(yaw, 0.0, 0.0));
    pitch_waypts.push_back(Eigen::Vector3d(pitch, 0.0, 0.0));
    waypt_idx.push_back(i);

    last_yaw = yaw;
    last_pitch = pitch;
  }

  // The robot comes to rest at the end of the segment, so hold the last heading.
  const Eigen::Vector3d end_yaw(last_yaw, 0.0, 0.0);
  const Eigen::Vector3d end_pitch(last_pitch, 0.0, 0.0);

  local_data_.yaw_traj_ = fitAngleBspline(yaw_waypts, waypt_idx, start_yaw, end_yaw, dt_yaw, 1);
  local_data_.yawdot_traj_ = local_data_.yaw_traj_.getDerivative();
  local_data_.yawdotdot_traj_ = local_data_.yawdot_traj_.getDerivative();

  local_data_.pitch_traj_ =
    fitAngleBspline(pitch_waypts, waypt_idx, start_pitch, end_pitch, dt_yaw, 2);
  local_data_.pitchdot_traj_ = local_data_.pitch_traj_.getDerivative();
  local_data_.pitchdotdot_traj_ = local_data_.pitchdot_traj_.getDerivative();

  plan_data_.path_yaw_.clear();
  plan_data_.path_pitch_.clear();
  for (int i = 0; i < seg_num; ++i) {
    plan_data_.path_yaw_.push_back(yaw_waypts[i](0));
    plan_data_.path_pitch_.push_back(pitch_waypts[i](0));
  }
  plan_data_.dt_yaw_ = dt_yaw;
  plan_data_.dt_yaw_path_ = dt_yaw;

  SPDLOG_INFO("plan heading: {}", (node_->now() - t1).seconds());
}

void PlanningManager::calcNextYaw(const double & last_yaw, double & yaw)
{
  // round yaw to [-PI, PI]

  double round_last = last_yaw;

  while (round_last < -M_PI) {
    round_last += 2 * M_PI;
  }
  while (round_last > M_PI) {
    round_last -= 2 * M_PI;
  }

  double diff = yaw - round_last;

  if (fabs(diff) <= M_PI) {
    yaw = last_yaw + diff;
  } else if (diff > M_PI) {
    yaw = last_yaw + diff - 2 * M_PI;
  } else if (diff < -M_PI) {
    yaw = last_yaw + diff + 2 * M_PI;
  }
}

}  // namespace amphix

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>("planning_manager_node");
  amphix::log::initialize("asr_sdm_planning_manager");

  {
    amphix::TopoReplanFSM topo_replan;
    topo_replan.init(nh);

    std::this_thread::sleep_for(std::chrono::seconds(1));

    // Multi-threaded so a 2D goal pose can be recorded while the FSM timer is
    // still inside a plan, and that plan can be discarded.
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(nh);
    executor.spin();
  }

  amphix::log::shutdown();
  rclcpp::shutdown();

  return 0;
}
