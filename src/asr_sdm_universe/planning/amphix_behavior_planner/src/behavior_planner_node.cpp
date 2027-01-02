/// ROS 2 node: plans the robot's speed along its reference path, and a steering direction away
/// from or back to it (nine heading-rate options), with a POMDP over the intentions of nearby
/// agents (after Context-POMDP), solved on the CPU with HyP-DESPOT.
///
/// Subscribes
///   ~/input/path       nav_msgs/Path                              reference path; planning frame;
///                                                    pose stamps: when its trajectory is there
///   ~/input/odometry   nav_msgs/Odometry                          pose, speed, heading = body +x
///   ~/input/objects    autoware_perception_msgs/PredictedObjects  agents and their predicted paths
///   ~/input/corridor   asr_sdm_planning_msgs/ReferenceCorridor   free space beside the path
///   ~/input/joint_states  sensor_msgs/JointState                where the body is behind the head
///   ~/input/robot_description  std_msgs/String (latched)        URDF: how many joints it has
/// Publishes
///   ~/output/velocity_command  asr_sdm_planning_msgs/VelocityCommand  once per control period
///   ~/output/detour_request    asr_sdm_planning_msgs/DetourRequest      while a detour is wanted
///   ~/debug/markers            visualization_msgs/MarkerArray           robot, agents, intentions
///
/// Odometry and objects in another frame than the path are transformed with tf2.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <asr_sdm_planning_msgs/msg/detour_option.hpp>
#include <asr_sdm_planning_msgs/msg/detour_request.hpp>
#include <asr_sdm_planning_msgs/msg/reference_corridor.hpp>
#include <asr_sdm_planning_msgs/msg/velocity_command.hpp>
#include <asr_sdm_robot_layout/robot_layout_subscription.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "amphix_behavior_planner/behavior_planner.hpp"
#include "amphix_behavior_planner/detour_planner.hpp"

namespace amphix::behavior_planner
{

namespace
{

using asr_sdm_planning_msgs::msg::DetourOption;
using asr_sdm_planning_msgs::msg::DetourRequest;
using asr_sdm_planning_msgs::msg::ReferenceCorridor;
using asr_sdm_planning_msgs::msg::VelocityCommand;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::Shape;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

constexpr std::uint8_t kModeNoOdometry = VelocityCommand::MODE_NO_ODOMETRY;

Vec3 toVec3(const geometry_msgs::msg::Point & p) { return Vec3(p.x, p.y, p.z); }

geometry_msgs::msg::Point toPoint(const Vec3 & v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

Eigen::Quaterniond toQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  if (quat.norm() < 1e-9) {
    return Eigen::Quaterniond::Identity();
  }
  return quat.normalized();
}

std::uint64_t hashUuid(const std::array<std::uint8_t, 16> & uuid)
{
  std::uint64_t h = 1469598103934665603ULL;  // FNV-1a
  for (std::uint8_t byte : uuid) {
    h = (h ^ byte) * 1099511628211ULL;
  }
  return h;
}

double radiusOf(const Shape & shape, double fallback)
{
  double r = 0.0;
  switch (shape.type) {
    case Shape::BOUNDING_BOX:
      r = 0.5 * std::hypot(shape.dimensions.x, shape.dimensions.y);
      break;
    case Shape::CYLINDER:
      r = 0.5 * shape.dimensions.x;
      break;
    case Shape::POLYGON:
      for (const auto & p : shape.footprint.points) {
        r = std::max(r, std::hypot(static_cast<double>(p.x), static_cast<double>(p.y)));
      }
      break;
    default:
      break;
  }
  return r > 0.0 ? r : fallback;
}

/// When the trajectory passes each pose [s], from the stamps of the poses. Empty when they do not
/// tell: many publishers leave them unset or give all poses the stamp of the path.
std::vector<double> timesOf(const nav_msgs::msg::Path & path)
{
  std::vector<double> times;
  times.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    const auto & first = path.poses.front().header.stamp;
    const auto & stamp = pose.header.stamp;
    times.push_back(
      static_cast<double>(stamp.sec) - static_cast<double>(first.sec) +
      1e-9 * (static_cast<double>(stamp.nanosec) - static_cast<double>(first.nanosec)));
  }
  if (times.empty() || !(times.back() > 0.0) || !std::is_sorted(times.begin(), times.end())) {
    times.clear();
  }
  return times;
}

std_msgs::msg::ColorRGBA color(float r, float g, float b, float a)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

}  // namespace

class BehaviorPlannerNode : public rclcpp::Node
{
public:
  explicit BehaviorPlannerNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("behavior_planner", options)
  {
    PlannerParams params = declareParameters();
    planner_ = std::make_unique<BehaviorPlanner>(params);
    declareDetour(params);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // A transient-local subscription only connects to transient-local publishers.
    rclcpp::QoS path_qos(1);
    if (declare_parameter<bool>("path_transient_local", false)) {
      path_qos.transient_local();
    }
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "~/input/path", path_qos,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        path_msg_ = msg;
        path_changed_ = true;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odometry", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        odom_msg_ = msg;
        odom_received_ = now();
      });
    objects_sub_ = create_subscription<PredictedObjects>(
      "~/input/objects", rclcpp::QoS(10),
      [this](PredictedObjects::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        objects_msg_ = msg;
        objects_received_ = now();
      });

    if (declare_parameter<bool>("body.use_joint_states", true)) {
      layout_sub_ = std::make_unique<RobotLayoutSubscription>(
        *this, "~/input/robot_description", [this](const RobotLayout & layout) {
          std::lock_guard<std::mutex> lock(mutex_);
          new_layout_ = layout;
        });
    }

    command_pub_ = create_publisher<VelocityCommand>("~/output/velocity_command", rclcpp::QoS(10));
    marker_pub_ = create_publisher<MarkerArray>("~/debug/markers", rclcpp::QoS(1));
    if (detour_planner_) {
      corridor_sub_ = create_subscription<ReferenceCorridor>(
        "~/input/corridor", rclcpp::QoS(1),
        [this](ReferenceCorridor::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          corridor_msg_ = msg;
          corridor_received_ = now();
        });
      detour_pub_ = create_publisher<DetourRequest>("~/output/detour_request", rclcpp::QoS(1));
    }

    // The search blocks for planning_time; run it apart from the subscriptions.
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(params.model.step_duration), [this]() {onTimer();},
      timer_group_);

    RCLCPP_INFO(
      get_logger(),
      "behavior planner ready: %.2f Hz, %.2f s search, %.2f s command latency, %d scenarios, "
      "%d threads, steering %s (%d actions), detours %s",
      1.0 / params.model.step_duration, params.solver.planning_time, params.command_latency,
      params.solver.num_scenarios, params.solver.num_threads, params.model.steering.enabled ? "on" : "off",
      params.model.steering.enabled ?
      VelocityPomdp::kNumSpeedActions * VelocityPomdp::kNumSteerings :
      VelocityPomdp::kNumSpeedActions, detour_planner_ ? "on" : "off");
  }

private:
  PlannerParams declareParameters()
  {
    PlannerParams p;
    const double rate = declare_parameter<double>("control_rate", 3.0);
    if (rate <= 0.0) {
      throw std::invalid_argument("control_rate must be > 0");
    }
    p.model.step_duration = 1.0 / rate;

    RobotParams & r = p.model.robot;
    r.max_speed = declare_parameter<double>("robot.max_speed", r.max_speed);
    r.acceleration = declare_parameter<double>("robot.acceleration", r.acceleration);
    r.deceleration = declare_parameter<double>("robot.deceleration", r.deceleration);
    r.front_length = declare_parameter<double>("robot.front_length", r.front_length);
    r.rear_length = declare_parameter<double>("robot.rear_length", r.rear_length);
    r.radius = declare_parameter<double>("robot.radius", r.radius);

    body_model::BodyModelParams & bm = p.model.body;
    joint_states_timeout_ = declare_parameter<double>("body.joint_states_timeout", 0.5);
    bm.front_length = declare_parameter<double>("body.front_length", bm.front_length);
    bm.first_joint = declare_parameter<double>("body.first_joint", bm.first_joint);
    bm.yaw_to_pitch = declare_parameter<double>("body.yaw_to_pitch", bm.yaw_to_pitch);
    bm.joint_spacing = declare_parameter<double>("body.joint_spacing", bm.joint_spacing);
    bm.last_unit = declare_parameter<double>("body.last_unit", bm.last_unit);
    bm.control_link_length =
      declare_parameter<double>("body.control_link_length", bm.control_link_length);
    bm.control_damping = declare_parameter<double>("body.control_damping", bm.control_damping);
    bm.joint_limit = declare_parameter<double>("body.joint_limit", bm.joint_limit);

    ModelParams & m = p.model;
    m.crash_penalty = declare_parameter<double>("model.crash_penalty", m.crash_penalty);
    m.crash_base_speed_sq =
      declare_parameter<double>("model.crash_base_speed_sq", m.crash_base_speed_sq);
    m.speed_reward_factor =
      declare_parameter<double>("model.speed_reward_factor", m.speed_reward_factor);
    m.decel_penalty = declare_parameter<double>("model.decel_penalty", m.decel_penalty);
    m.accel_penalty = declare_parameter<double>("model.accel_penalty", m.accel_penalty);
    m.proximity_penalty =
      declare_parameter<double>("model.proximity_penalty", m.proximity_penalty);
    m.collision_margin = declare_parameter<double>("model.collision_margin", m.collision_margin);
    m.stop_at_path_end = declare_parameter<bool>("model.stop_at_path_end", m.stop_at_path_end);
    m.goal_tolerance = declare_parameter<double>("model.goal_tolerance", m.goal_tolerance);
    m.goal_deceleration =
      declare_parameter<double>("model.goal_deceleration", m.goal_deceleration);
    m.stop_speed = declare_parameter<double>("model.stop_speed", m.stop_speed);
    m.agent_speed_noise =
      declare_parameter<double>("model.agent_speed_noise", m.agent_speed_noise);
    m.agent_heading_noise =
      declare_parameter<double>("model.agent_heading_noise", m.agent_heading_noise);
    m.obs_position_resolution =
      declare_parameter<double>("model.obs_position_resolution", m.obs_position_resolution);
    m.obs_speed_resolution =
      declare_parameter<double>("model.obs_speed_resolution", m.obs_speed_resolution);
    m.policy_lateral_buffer =
      declare_parameter<double>("model.policy_lateral_buffer", m.policy_lateral_buffer);
    m.policy_gap_buffer = declare_parameter<double>("model.policy_gap_buffer", m.policy_gap_buffer);

    SteeringParams & st = m.steering;
    st.enabled = declare_parameter<bool>("steering.enabled", st.enabled);
    st.max_yaw_rate = declare_parameter<double>("steering.max_yaw_rate", st.max_yaw_rate);
    st.max_pitch_rate = declare_parameter<double>("steering.max_pitch_rate", st.max_pitch_rate);
    st.max_curvature = declare_parameter<double>("steering.max_curvature", st.max_curvature);
    st.max_yaw_offset = declare_parameter<double>("steering.max_yaw_offset", st.max_yaw_offset);
    st.max_pitch_offset =
      declare_parameter<double>("steering.max_pitch_offset", st.max_pitch_offset);
    st.max_lateral_offset =
      declare_parameter<double>("steering.max_lateral_offset", st.max_lateral_offset);
    st.max_vertical_offset =
      declare_parameter<double>("steering.max_vertical_offset", st.max_vertical_offset);
    st.lateral_offset_penalty =
      declare_parameter<double>("steering.lateral_offset_penalty", st.lateral_offset_penalty);
    st.vertical_offset_penalty =
      declare_parameter<double>("steering.vertical_offset_penalty", st.vertical_offset_penalty);
    st.steering_penalty =
      declare_parameter<double>("steering.steering_penalty", st.steering_penalty);
    st.obs_heading_resolution =
      declare_parameter<double>("steering.obs_heading_resolution", st.obs_heading_resolution);
    st.policy_return_distance =
      declare_parameter<double>("steering.policy_return_distance", st.policy_return_distance);
    st.policy_avoid_distance =
      declare_parameter<double>("steering.policy_avoid_distance", st.policy_avoid_distance);

    BeliefParams & b = p.belief;
    b.constant_velocity_prior =
      declare_parameter<double>("belief.constant_velocity_prior", b.constant_velocity_prior);
    b.stop_prior = declare_parameter<double>("belief.stop_prior", b.stop_prior);
    b.smoothing = declare_parameter<double>("belief.smoothing", b.smoothing);
    b.agent_timeout = declare_parameter<double>("belief.agent_timeout", b.agent_timeout);
    b.max_agents = static_cast<int>(
      declare_parameter<int64_t>("belief.max_agents", b.max_agents));
    b.max_agent_distance =
      declare_parameter<double>("belief.max_agent_distance", b.max_agent_distance);
    default_agent_radius_ = declare_parameter<double>("belief.default_agent_radius", 0.3);
    if (b.max_agents > kMaxAgents) {
      RCLCPP_WARN(
        get_logger(), "belief.max_agents %d is above the limit, using %d", b.max_agents,
        kMaxAgents);
      b.max_agents = kMaxAgents;
    }

    SolverParams & s = p.solver;
    s.planning_time = declare_parameter<double>("solver.planning_time", 0.8 / rate);
    s.num_scenarios =
      static_cast<int>(declare_parameter<int64_t>("solver.num_scenarios", s.num_scenarios));
    s.search_depth =
      static_cast<int>(declare_parameter<int64_t>("solver.search_depth", s.search_depth));
    s.discount = declare_parameter<double>("solver.discount", s.discount);
    s.max_policy_sim_len = static_cast<int>(
      declare_parameter<int64_t>("solver.max_policy_sim_len", s.max_policy_sim_len));
    s.pruning_constant = declare_parameter<double>("solver.pruning_constant", s.pruning_constant);
    s.exploration_constant =
      declare_parameter<double>("solver.exploration_constant", s.exploration_constant);
    s.xi = declare_parameter<double>("solver.xi", s.xi);
    s.num_threads =
      static_cast<int>(declare_parameter<int64_t>("solver.num_threads", s.num_threads));
    s.seed = static_cast<unsigned int>(declare_parameter<int64_t>("solver.seed", s.seed));
    s.quiet = declare_parameter<bool>("solver.quiet", s.quiet);
    if (s.planning_time >= p.model.step_duration) {
      RCLCPP_WARN(
        get_logger(), "solver.planning_time %.3f s is not shorter than the control period %.3f s",
        s.planning_time, p.model.step_duration);
    }

    p.command_latency = declare_parameter<double>("command_latency", -1.0);
    if (p.command_latency < 0.0) {
      p.command_latency = s.planning_time;
    }
    p.max_path_deviation = declare_parameter<double>("max_path_deviation", p.max_path_deviation);
    odometry_timeout_ = declare_parameter<double>("odometry_timeout", 0.5);
    objects_timeout_ = declare_parameter<double>("objects_timeout", 1.0);
    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    return p;
  }

  void declareDetour(const PlannerParams & params)
  {
    DetourParams & d = detour_params_;
    const bool enabled = declare_parameter<bool>("detour.enabled", false);
    d.lookahead = declare_parameter<double>("detour.lookahead", d.lookahead);
    d.max_agent_speed = declare_parameter<double>("detour.max_agent_speed", d.max_agent_speed);
    d.min_probability = declare_parameter<double>("detour.min_probability", d.min_probability);
    d.timing_margin = declare_parameter<double>("detour.timing_margin", d.timing_margin);
    d.clearance = declare_parameter<double>("detour.clearance", d.clearance);
    d.min_turn_radius = declare_parameter<double>("detour.min_turn_radius", d.min_turn_radius);
    d.value_margin = declare_parameter<double>("detour.value_margin", d.value_margin);
    d.commit_cycles =
      static_cast<int>(declare_parameter<int64_t>("detour.commit_cycles", d.commit_cycles));
    d.urgent_margin = declare_parameter<double>("detour.urgent_margin", d.urgent_margin);
    d.urgent_timing_margin =
      declare_parameter<double>("detour.urgent_timing_margin", d.urgent_timing_margin);
    d.horizon = declare_parameter<double>("detour.horizon", d.horizon);
    d.num_scenarios =
      static_cast<int>(declare_parameter<int64_t>("detour.num_scenarios", d.num_scenarios));
    corridor_timeout_ = declare_parameter<double>("detour.corridor_timeout", 1.0);
    if (!enabled) {
      return;
    }
    if (params.model.steering.enabled) {
      // The search would count on heading rates that nobody carries out, and brake late.
      throw std::invalid_argument("detour.enabled needs steering.enabled: false");
    }
    detour_planner_ =
      std::make_unique<DetourPlanner>(params.model, d, params.solver.discount, params.solver.seed);
  }

  /// Plans with the body of this robot from now on. The planners start over: they are made for a
  /// number of joints.
  void useLayout(const RobotLayout & layout)
  {
    PlannerParams params = planner_->params();
    const int num_joints = static_cast<int>(layout.numJoints());
    constexpr int kMaxJoints = (VelocityPomdp::kMaxCorners - 2) / 2;
    body_model::BodyModelParams body = params.model.body;
    body.num_joints = num_joints;
    RobotParams & r = params.model.robot;
    if (r.rear_length < body.rearLength()) {
      RCLCPP_INFO(
        get_logger(), "robot.rear_length %.2f m is too short for %d joints, using %.2f m",
        r.rear_length, num_joints, body.rearLength());
      r.rear_length = body.rearLength();
    }
    const bool use_angles = num_joints >= 1 && num_joints <= kMaxJoints;
    if (use_angles) {
      params.model.body = body;
    } else {
      RCLCPP_ERROR(
        get_logger(), "the robot has %d joints, the joint angles can be used of 1 to %d: the body "
        "is taken to lie on the path behind the head", num_joints, kMaxJoints);
    }

    planner_.reset();  // there can only be one
    planner_ = std::make_unique<BehaviorPlanner>(params);
    if (!path_points_.empty()) {
      planner_->setPath(path_points_, path_times_);
    }
    if (detour_planner_) {
      detour_planner_ = std::make_unique<DetourPlanner>(
        params.model, detour_params_, params.solver.discount, params.solver.seed);
    }
    body_known_.reset();
    if (use_angles) {
      joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "~/input/joint_states", rclcpp::QoS(10),
        [this, names = layout.joint_names](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          onJointStates(*msg, names);
        });
    }
  }

  /// Transform from `source` to `target`; identity when either is empty or they are equal.
  std::optional<Eigen::Isometry3d> lookup(const std::string & target, const std::string & source)
  {
    if (target.empty() || source.empty() || target == source) {
      return Eigen::Isometry3d::Identity();
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
      Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
      iso.translation() = Vec3(
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
      iso.linear() = toQuaternion(tf.transform.rotation).toRotationMatrix();
      return iso;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "no transform %s <- %s: %s", target.c_str(),
        source.c_str(), e.what());
      return std::nullopt;
    }
  }

  std::vector<AgentObservation> toAgents(
    const PredictedObjects & msg, const Eigen::Isometry3d & to_planning) const
  {
    std::vector<AgentObservation> agents;
    agents.reserve(msg.objects.size());
    for (const auto & object : msg.objects) {
      const auto & kin = object.kinematics;
      AgentObservation agent;
      agent.id = hashUuid(object.object_id.uuid);
      const auto & pose = kin.initial_pose_with_covariance.pose;
      agent.position = to_planning * toVec3(pose.position);
      // Object twist is in the object frame.
      const auto & lin = kin.initial_twist_with_covariance.twist.linear;
      agent.velocity =
        to_planning.linear() * (toQuaternion(pose.orientation) * Vec3(lin.x, lin.y, lin.z));
      agent.radius = radiusOf(object.shape, default_agent_radius_);
      for (const auto & predicted : kin.predicted_paths) {
        if (predicted.path.size() < 2) {
          continue;
        }
        std::vector<Vec3> points;
        points.reserve(predicted.path.size());
        for (const auto & p : predicted.path) {
          points.push_back(to_planning * toVec3(p.position));
        }
        ReferencePath path(points);
        if (path.size() < 2) {
          continue;
        }
        agent.predicted_paths.push_back(std::move(path));
        agent.path_confidences.push_back(predicted.confidence);
      }
      agents.push_back(std::move(agent));
    }
    return agents;
  }

  /// `names`: yaw and pitch of each joint, from the head on.
  void onJointStates(
    const sensor_msgs::msg::JointState & msg, const std::vector<std::string> & names)
  {
    body_model::JointAngles angles;
    for (const std::string & name : names) {
      const auto it = std::find(msg.name.begin(), msg.name.end(), name);
      const auto i = static_cast<std::size_t>(it - msg.name.begin());
      if (i >= msg.position.size()) {
        return;  // of another part of the robot
      }
      angles.push_back(msg.position[i]);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    joint_angles_ = std::move(angles);
    joints_received_ = now();
  }

  void onTimer()
  {
    nav_msgs::msg::Path::ConstSharedPtr path_msg;
    nav_msgs::msg::Odometry::ConstSharedPtr odom_msg;
    PredictedObjects::ConstSharedPtr objects_msg;
    bool path_changed = false;
    rclcpp::Time odom_received;
    rclcpp::Time objects_received;
    RobotObservation robot;
    std::optional<RobotLayout> new_layout;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      new_layout.swap(new_layout_);
      path_msg = path_msg_;
      odom_msg = odom_msg_;
      objects_msg = objects_msg_;
      path_changed = path_changed_;
      path_changed_ = false;
      odom_received = odom_received_;
      objects_received = objects_received_;
      if (!joint_angles_.empty() && (now() - joints_received_).seconds() <= joint_states_timeout_) {
        robot.joint_angles = joint_angles_;
      }
    }
    if (new_layout) {
      useLayout(*new_layout);
    }
    const rclcpp::Time stamp = now();

    if (path_changed && path_msg) {
      std::vector<Vec3> points;
      points.reserve(path_msg->poses.size());
      for (const auto & pose : path_msg->poses) {
        points.push_back(toVec3(pose.pose.position));
      }
      std::vector<double> times = timesOf(*path_msg);
      // Publishers often repeat the same path; only a different one resets the progress hint.
      if (points != path_points_ || times != path_times_ || path_msg->header.frame_id != frame_id_)
      {
        planner_->setPath(points, times);
        path_points_ = std::move(points);
        path_times_ = std::move(times);
        frame_id_ = path_msg->header.frame_id;
        RCLCPP_INFO(
          get_logger(), "reference path: %zu poses, %.2f m, %s, frame '%s'",
          path_msg->poses.size(), planner_->path().length(),
          path_times_.empty() ? "no times" : "with times", frame_id_.c_str());
      }
    }

    VelocityCommand cmd;
    cmd.header.stamp = stamp;
    cmd.header.frame_id = frame_id_;
    if (path_msg) {
      cmd.path_stamp = path_msg->header.stamp;
    }

    std::optional<Eigen::Isometry3d> odom_tf;
    if (odom_msg && (stamp - odom_received).seconds() <= odometry_timeout_) {
      odom_tf = lookup(frame_id_, odom_msg->header.frame_id);
    }
    if (!odom_tf) {
      cmd.mode = kModeNoOdometry;
      cmd.action = VelocityCommand::ACTION_DECELERATE;
      cmd.value = std::numeric_limits<double>::quiet_NaN();
      cmd.path_length = planner_->path().length();
      publish(cmd);
      return;
    }

    robot.position = *odom_tf * toVec3(odom_msg->pose.pose.position);
    const auto & lin = odom_msg->twist.twist.linear;
    robot.speed = Vec3(lin.x, lin.y, lin.z).norm();
    // Body +x is the heading of the nonholonomic head.
    robot.heading =
      odom_tf->linear() * (toQuaternion(odom_msg->pose.pose.orientation) * Vec3::UnitX());

    std::vector<AgentObservation> agents;
    double agents_stamp = stamp.seconds();
    if (objects_msg) {
      const double age = (stamp - objects_received).seconds();
      const rclcpp::Time header_stamp(objects_msg->header.stamp, get_clock()->get_clock_type());
      const double header_seconds = header_stamp.seconds() > 0.0 ? header_stamp.seconds() :
        objects_received.seconds();
      if (age <= objects_timeout_) {
        if (const auto to_planning = lookup(frame_id_, objects_msg->header.frame_id)) {
          agents = toAgents(*objects_msg, *to_planning);
        }
        agents_stamp = header_seconds;
      } else {
        // Stale: let the tracker forget the agents, in the clock of the object stamps.
        agents_stamp = header_seconds + age;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "objects are %.1f s old, planning without agents",
          age);
      }
    }

    const Decision d = planner_->plan(robot, agents, agents_stamp);
    reportBody(d);
    cmd.mode = static_cast<std::uint8_t>(d.mode);
    cmd.action = static_cast<std::uint8_t>(d.action);
    cmd.target_speed = d.target_speed;
    cmd.acceleration = d.acceleration;
    cmd.current_speed = d.current_speed;
    cmd.path_progress = d.progress;
    cmd.path_length = d.path_length;
    cmd.lateral_error = d.lateral_error;
    cmd.num_agents = static_cast<std::uint32_t>(d.num_agents);
    cmd.search_time = d.search_time;
    cmd.value = d.value;
    cmd.steering = static_cast<std::uint8_t>(d.steering);
    cmd.yaw_rate = d.yaw_rate;
    cmd.pitch_rate = d.pitch_rate;
    cmd.lateral_offset = d.lateral_offset;
    cmd.vertical_offset = d.vertical_offset;
    cmd.yaw_offset = d.yaw_offset;
    cmd.pitch_offset = d.pitch_offset;
    cmd.target_lateral_offset = d.target_lateral_offset;
    cmd.target_vertical_offset = d.target_vertical_offset;
    cmd.target_yaw_offset = d.target_yaw_offset;
    cmd.target_pitch_offset = d.target_pitch_offset;
    publish(cmd);
    planDetour(cmd.path_stamp, stamp);

    RCLCPP_DEBUG(
      get_logger(),
      "%s %s %s: v=%.2f (%.2f at the start) -> %.2f m/s, offset (%.2f, %.2f) -> (%.2f, %.2f) m, s=%.2f/%.2f m, "
      "%d agents, %.3f s",
      modeName(d.mode), VelocityPomdp::actionName(d.action),
      VelocityPomdp::steeringName(d.steering), d.current_speed, d.start_speed, d.target_speed,
      d.lateral_offset, d.vertical_offset, d.target_lateral_offset, d.target_vertical_offset, d.progress,
      d.path_length, d.num_agents, d.search_time);
    if (publish_markers_ && d.mode != DecisionMode::kNoPath) {
      publishMarkers(d, robot, stamp);
    }
  }

  void reportBody(const Decision & d)
  {
    if (d.mode == DecisionMode::kNoPath || d.mode == DecisionMode::kOffPath ||
      planner_->params().model.steering.enabled)
    {
      return;  // not calculated
    }
    if (body_known_ && *body_known_ == d.jointed_body) {
      return;
    }
    body_known_ = d.jointed_body;
    if (d.jointed_body) {
      RCLCPP_INFO(get_logger(), "the body is where the joint angles put it");
    } else {
      RCLCPP_WARN(
        get_logger(), "no joint angles: the body is taken to lie on the path behind the head");
    }
  }

  /// After the speed command is out, so that it does not wait for this.
  void planDetour(const builtin_interfaces::msg::Time & path_stamp, const rclcpp::Time & stamp)
  {
    detour_.reset();
    if (!detour_planner_) {
      return;
    }
    ReferenceCorridor::ConstSharedPtr msg;
    rclcpp::Time received;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      msg = corridor_msg_;
      received = corridor_received_;
    }
    const PlanningContextConstPtr start = planner_->startContext();
    // Arc lengths only mean something on the same path. No reset: just after a new path its
    // corridor may still be on the way.
    if (!start || !msg || msg->path_stamp != path_stamp ||
      (stamp - received).seconds() > corridor_timeout_)
    {
      return;
    }
    const SteeringParams & sp = planner_->params().model.steering;
    Corridor corridor;
    corridor.start = msg->start;
    corridor.spacing = msg->spacing;
    const std::size_t n = std::min(
      {msg->left.size(), msg->right.size(), msg->up.size(), msg->down.size()});
    for (std::size_t i = 0; i < n; ++i) {
      corridor.bounds.push_back(
        Corridor::Bounds{msg->left[i], msg->right[i], msg->up[i], msg->down[i]});
    }
    for (std::size_t i = 0; i < std::min(msg->nominal_left.size(), msg->nominal_up.size()); ++i) {
      corridor.nominal.push_back(Corridor::Offset{msg->nominal_left[i], msg->nominal_up[i]});
    }
    corridor.limitTo(sp.max_lateral_offset, sp.max_vertical_offset);
    detour_ = detour_planner_->plan(*start, corridor, msg->closed_sides);

    const DetourPlanner::Status & status = detour_planner_->status();
    if (status.blocked) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "path blocked: stay %.2f, best detour %s %.2f (%d cycles%s%s)", status.stay_value,
        status.best_side == VelocityPomdp::kCenter ? "none" :
        VelocityPomdp::steeringName(status.best_side), status.best_value, status.cycles,
        status.urgent ? ", urgent" : "", status.tight ? ", tight" : "");
    }
    if (!detour_) {
      return;
    }
    DetourRequest request;
    request.header.stamp = stamp;
    request.header.frame_id = frame_id_;
    request.path_stamp = path_stamp;
    // The detour counts from when the command of this cycle takes effect.
    const rclcpp::Time from = stamp + rclcpp::Duration::from_seconds(start->agent_lead_time);
    request.options.push_back(toOption(*detour_, from));
    for (const Detour & other : detour_planner_->alternatives()) {
      request.options.push_back(toOption(other, from));
    }
    detour_pub_->publish(request);
  }

  /// `from`: the time the detour counts from.
  static DetourOption toOption(const Detour & detour, const rclcpp::Time & from)
  {
    DetourOption option;
    option.side = static_cast<std::uint8_t>(detour.side);
    option.offset = detour.offset;
    for (const Vec3 & p : detour.guide) {
      option.guide.push_back(toPoint(p));
    }
    for (const Vec3 & p : detour.keep_out) {
      option.keep_out.push_back(toPoint(p));
    }
    option.keep_out_radius = detour.keep_out_radius;
    for (const double until : detour.keep_out_until) {
      option.keep_out_until.push_back(
        std::isfinite(until) ?
        static_cast<builtin_interfaces::msg::Time>(from + rclcpp::Duration::from_seconds(until)) :
        builtin_interfaces::msg::Time());
    }
    option.keep_out_margin = detour.keep_out_margin;
    return option;
  }

  void publish(const VelocityCommand & cmd)
  {
    if (cmd.mode != last_mode_) {
      RCLCPP_INFO(get_logger(), "mode: %s", modeLabel(cmd.mode));
      last_mode_ = cmd.mode;
    }
    command_pub_->publish(cmd);
  }

  static const char * modeLabel(std::uint8_t mode)
  {
    if (mode == kModeNoOdometry) {
      return "NO_ODOMETRY";
    }
    return modeName(static_cast<DecisionMode>(mode));
  }

  void publishMarkers(const Decision & d, const RobotObservation & robot, const rclcpp::Time & stamp)
  {
    MarkerArray array;
    Marker clear;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);

    auto make = [&](const std::string & ns, int id, int type) {
        Marker m;
        m.header.frame_id = frame_id_;
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = Marker::ADD;
        m.pose.orientation.w = 1.0;
        return m;
      };

    const PlannerParams & p = planner_->params();
    const ReferencePath & path = planner_->path();

    // Robot body as the model sees it, from the joint angles or with its offset and heading in the
    // path frame, colored by the speed action.
    const PlanningContextConstPtr ctx = planner_->lastContext();
    const PredictedBodyConstPtr shape = d.jointed_body && ctx ? ctx->body : nullptr;
    Marker body = make("robot", 0, Marker::LINE_STRIP);
    body.scale.x = 2.0 * p.model.robot.radius;
    body.color = d.action == VelocityPomdp::kAccelerate ? color(0.1f, 0.8f, 0.1f, 0.6f) :
      d.action == VelocityPomdp::kDecelerate ? color(0.9f, 0.2f, 0.1f, 0.6f) :
      color(0.9f, 0.8f, 0.1f, 0.6f);
    const double along = std::cos(d.yaw_offset) * std::cos(d.pitch_offset);
    const double left = std::sin(d.yaw_offset) * std::cos(d.pitch_offset);
    const double up = std::sin(d.pitch_offset);
    const int samples = 6;
    for (int i = 0; shape && i < shape->numCorners(); ++i) {
      body.points.push_back(toPoint(shape->cornerAt(d.progress, i)));
    }
    for (int i = 0; !shape && i <= samples; ++i) {
      const double l = -p.model.robot.rear_length +
        (p.model.robot.rear_length + p.model.robot.front_length) * i / samples;
      body.points.push_back(
        toPoint(
          path.offsetPoint(
            d.progress + l * along, d.lateral_offset + l * left, d.vertical_offset + l * up)));
    }
    array.markers.push_back(body);

    if (p.model.steering.enabled) {
      // Heading the steering action turns to by the end of the period.
      const ReferencePath::Frame frame = path.frameAt(d.progress);
      const double cp = std::cos(d.target_pitch_offset);
      const Vec3 heading = cp * (std::cos(d.target_yaw_offset) * frame.tangent +
        std::sin(d.target_yaw_offset) * frame.left) + std::sin(d.target_pitch_offset) * frame.up;
      const Vec3 from = path.offsetPoint(d.progress, d.lateral_offset, d.vertical_offset);
      Marker arrow = make("steering", 0, Marker::ARROW);
      arrow.scale.x = 0.05;
      arrow.scale.y = 0.12;
      arrow.scale.z = 0.15;
      arrow.color = d.steering == VelocityPomdp::kCenter ? color(0.8f, 0.8f, 0.8f, 0.8f) :
        color(0.0f, 0.9f, 0.9f, 0.9f);
      arrow.points.push_back(toPoint(from));
      arrow.points.push_back(toPoint(from + heading * (p.model.robot.front_length + 0.7)));
      array.markers.push_back(arrow);
    }

    Marker label = make("robot", 1, Marker::TEXT_VIEW_FACING);
    label.pose.position = toPoint(robot.position + Vec3(0.0, 0.0, 0.6));
    label.scale.z = 0.2;
    label.color = color(1.0f, 1.0f, 1.0f, 1.0f);
    std::ostringstream text;
    text.precision(2);
    text << std::fixed << modeName(d.mode) << " " << VelocityPomdp::actionName(d.action);
    if (p.model.steering.enabled) {
      text << " " << VelocityPomdp::steeringName(d.steering);
    }
    text << "\n" << d.current_speed << " -> " << d.target_speed << " m/s";
    if (p.model.steering.enabled) {
      text << "\noffset (" << d.lateral_offset << ", " << d.vertical_offset << ") -> ("
           << d.target_lateral_offset << ", " << d.target_vertical_offset << ") m";
    }
    label.text = text.str();
    array.markers.push_back(label);

    if (detour_) {
      Marker guide = make("detour", 0, Marker::LINE_STRIP);
      guide.scale.x = 0.06;
      guide.color = color(0.0f, 0.9f, 0.9f, 0.9f);
      for (const Vec3 & q : detour_->guide) {
        guide.points.push_back(toPoint(q));
      }
      array.markers.push_back(guide);
    }

    // Agents and their intentions; line opacity follows the intention probability.
    if (ctx) {
      int id = 0;
      for (const AgentContext & agent : ctx->agents) {
        const AgentObservation & obs = agent.observation;
        Marker sphere = make("agents", id++, Marker::SPHERE);
        sphere.pose.position = toPoint(obs.position);
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 2.0 * obs.radius;
        sphere.color = color(0.2f, 0.5f, 1.0f, 0.7f);
        array.markers.push_back(sphere);

        std::ostringstream probs;
        probs.precision(2);
        probs << std::fixed;
        for (std::size_t k = 0; k < agent.intentions.size(); ++k) {
          const Intention & intention = agent.intentions[k];
          const double prob = agent.probabilities[k];
          probs << (k ? " " : "") << prob;
          Marker line = make("intentions", id++, Marker::LINE_STRIP);
          line.scale.x = 0.05;
          line.color = color(1.0f, 0.5f, 0.0f, static_cast<float>(0.15 + 0.85 * prob));
          if (intention.type == IntentionType::kPath) {
            for (const Vec3 & q : obs.predicted_paths[intention.path_index].points()) {
              line.points.push_back(toPoint(q));
            }
          } else if (intention.type == IntentionType::kConstantVelocity) {
            line.color = color(0.6f, 0.2f, 1.0f, static_cast<float>(0.15 + 0.85 * prob));
            line.points.push_back(toPoint(obs.position));
            line.points.push_back(toPoint(obs.position + obs.velocity * 3.0));
          } else {
            continue;
          }
          array.markers.push_back(line);
        }
        Marker agent_label = make("agents", id++, Marker::TEXT_VIEW_FACING);
        agent_label.pose.position = toPoint(obs.position + Vec3(0.0, 0.0, obs.radius + 0.3));
        agent_label.scale.z = 0.15;
        agent_label.color = color(1.0f, 1.0f, 1.0f, 0.9f);
        agent_label.text = probs.str();
        array.markers.push_back(agent_label);
      }
    }
    marker_pub_->publish(array);
  }

  std::unique_ptr<BehaviorPlanner> planner_;
  std::unique_ptr<DetourPlanner> detour_planner_;  ///< null when disabled
  DetourParams detour_params_;
  std::optional<Detour> detour_;                   ///< requested in this cycle
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<PredictedObjects>::SharedPtr objects_sub_;
  std::unique_ptr<RobotLayoutSubscription> layout_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;  ///< with the layout
  rclcpp::Publisher<VelocityCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<ReferenceCorridor>::SharedPtr corridor_sub_;
  rclcpp::Publisher<DetourRequest>::SharedPtr detour_pub_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  nav_msgs::msg::Path::ConstSharedPtr path_msg_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_msg_;
  PredictedObjects::ConstSharedPtr objects_msg_;
  ReferenceCorridor::ConstSharedPtr corridor_msg_;
  rclcpp::Time corridor_received_;
  bool path_changed_ = false;
  rclcpp::Time odom_received_;
  rclcpp::Time objects_received_;
  body_model::JointAngles joint_angles_;   ///< empty before the first joint state
  rclcpp::Time joints_received_;

  std::optional<RobotLayout> new_layout_;  ///< until the next cycle uses it
  double joint_states_timeout_ = 0.5;
  std::optional<bool> body_known_;         ///< whether the last cycle knew the joint angles
  std::string frame_id_;
  std::vector<Vec3> path_points_;
  std::vector<double> path_times_;
  double default_agent_radius_ = 0.3;
  double odometry_timeout_ = 0.5;
  double objects_timeout_ = 1.0;
  double corridor_timeout_ = 1.0;
  bool publish_markers_ = true;
  std::uint8_t last_mode_ = 255;
};

}  // namespace amphix::behavior_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<amphix::behavior_planner::BehaviorPlannerNode>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
