// Copyright (c) Amphibious Robotics.
// High-level planning manager interface.

#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <asr_sdm_esdf_map/edt_environment.hpp>
#include <asr_sdm_planning_manager/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>

#include <asr_sdm_guidance_planner/guidance_planner.h>
#include <asr_sdm_local_path_modifier/topo_prm.h>
#include <asr_sdm_trajectory_optimizer/bspline_optimizer.h>
#include <asr_sdm_trajectory_optimizer/hermite_optimizer.h>
#include <bspline/non_uniform_bspline.h>

#include <asr_sdm_body_model/body_model.hpp>
#include <asr_sdm_planning_manager/body_clearance.hpp>
#include <asr_sdm_planning_manager/candidate_rating.hpp>
#include <asr_sdm_planning_manager/detour_check.hpp>
#include <asr_sdm_planning_manager/keep_out.hpp>
#include <asr_sdm_planning_manager/reference_corridor.hpp>
#include <asr_sdm_planning_msgs/msg/detour_option.hpp>
#include <asr_sdm_planning_msgs/msg/reference_corridor.hpp>
#include <asr_sdm_planning_msgs/msg/trajectory_clock.hpp>
#include <asr_sdm_robot_layout/robot_layout_subscription.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace amphix
{

// Planning Manager
// Key algorithms of mapping and planning are called

class PlanningManager
{
  // SECTION stable
public:
  PlanningManager();
  ~PlanningManager();

  /* main planning interface */
  // aborted is polled around the long searches. When it returns true the
  // attempt stops before it replaces the trajectory being followed.
  bool planGlobalTraj(
    const Eigen::Vector3d & start_pos, const std::function<bool()> & aborted = {});
  bool topoReplan(bool collide, const std::function<bool()> & aborted = {});

  void planHeading(const Eigen::Vector3d & start_yaw, const Eigen::Vector3d & start_pitch);
  void setStartMotion(
    const Eigen::Vector3d & start_vel, const Eigen::Vector3d & start_acc,
    const Eigen::Vector3d & start_yaw, const Eigen::Vector3d & start_pitch);

  void initPlanModules(const std::shared_ptr<rclcpp::Node> & nh);
  void resetPlan();
  void setGlobalWaypoints(vector<Eigen::Vector3d> & waypoints);
  // Body axis the robot should hold on arrival. A zero vector means no heading
  // was requested and the trajectory ends at rest, as it did before.
  void setGoalHeading(const Eigen::Vector3d & heading);

  bool checkTrajCollision(double & distance);

  // Where the body behind the head comes closer to the inflated map than
  // clearance on the trajectory being followed, in the order it gets there. None
  // if the joint angles are not known.
  std::vector<BodyConflict> checkBodyCollision(double clearance);
  double bodyClearance() const { return body_clearance_; }          // to be kept
  double bodyStopClearance() const { return body_stop_clearance_; }  // a contact
  // Move the trajectory being followed aside until the body stays clear of the
  // map. True when it is now the local trajectory. start_rate as in planDetour.
  bool makeRoomForBody(double start_rate, const std::function<bool()> & aborted = {});

  // Now, on the time line of the trajectories (start_time_, global_start_time_).
  // Wall time, unless a behavior planner sets the speed: then the clock that
  // traj_server advances, more slowly while the robot is held back. Its last
  // tick is returned as is, so it is never ahead of traj_server.
  rclcpp::Time trajNow();
  // False until traj_server's clock is known.
  bool trajClockReady();
  // header.stamp of the current reference path, zero without a behavior planner.
  const builtin_interfaces::msg::Time & referenceStamp() const { return reference_stamp_; }

  bool useBehaviorPlanner() const { return use_behavior_planner_; }
  // How fast the trajectory is being executed, as a fraction of its own speed,
  // for a trajectory that goes on at `speed` [m/s] from here. Not below what
  // keeps min_vel: a trajectory needs a direction to start in.
  double executionRate(double speed);
  // Go around the agents of a detour request. start_rate is the fraction of the
  // current trajectory's speed to start at (executionRate). True when the
  // detour is now the local trajectory. False leaves the trajectory as it is;
  // the side is then closed for behavior.detour.closed_time, unless aborted.
  bool planDetour(
    const asr_sdm_planning_msgs::msg::DetourOption & request, double start_rate,
    const std::function<bool()> & aborted = {});
  // Publish the free space beside the reference path, for the robot at position.
  void publishCorridor(const Eigen::Vector3d & position);

  PlanParameters pp_;
  LocalTrajData local_data_;
  GlobalTrajData global_data_;
  MidPlanData plan_data_;
  EDTEnvironment::Ptr edt_environment_;

private:
  /* ROS node handle (for time and logging) */
  std::shared_ptr<rclcpp::Node> node_;

  /* main planning algorithms & modules */
  ESDFMap::Ptr esdf_map_;

  unique_ptr<GuidancePlanner> guidance_planner_;
  unique_ptr<TopologyPRM> topo_prm_;
  vector<BsplineOptimizer::Ptr> bspline_optimizers_;
  // manager.use_hermite_optimizer: replan the topological candidates with the
  // joint space-time Hermite optimizer instead of the fixed-time B-spline one.
  bool use_hermite_optimizer_ = false;
  HermiteOptimizer::Params hermite_params_;

  Eigen::Vector3d start_yaw_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d start_pitch_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d start_vel_plan_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d start_acc_plan_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d goal_heading_{Eigen::Vector3d::Zero()};

  void updateTrajInfo();

  /* behavior planner (behavior.enable) */
  bool use_behavior_planner_ = false;
  std::mutex traj_clock_mutex_;
  std::optional<rclcpp::Time> traj_clock_;  // last tick of traj_server
  double traj_rate_ = 1.0;
  // Own group: ticks must arrive while the FSM timer is inside a plan.
  rclcpp::CallbackGroup::SharedPtr traj_clock_group_;
  rclcpp::Subscription<asr_sdm_planning_msgs::msg::TrajectoryClock>::SharedPtr traj_clock_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_path_pub_;
  builtin_interfaces::msg::Time reference_stamp_;
  void initBehaviorInterface();
  // Publish what the robot is going to follow from trajectory time start_t [s]
  // since global_start_time_ to the goal, detours around obstacles included.
  // A detour around agents does not move the nominal path.
  void publishReferencePath(double start_t, bool detour = false);

  /* detours around agents */
  // Agents of the last detour. They are not in the map, so a replan around an
  // obstacle has to be told about them too.
  vector<KeepOut> keep_outs_;
  ReferenceLine reference_line_;
  ReferenceLine nominal_line_;
  CorridorLimits corridor_limits_;
  DetourLimits detour_limits_;
  double detour_closed_time_ = 3.0;
  // Per steering side (VelocityCommand.STEERING_*), until when it is closed.
  std::array<rclcpp::Time, 9> side_closed_until_;
  rclcpp::Publisher<asr_sdm_planning_msgs::msg::ReferenceCorridor>::SharedPtr corridor_pub_;
  // Those the trajectory has passed at t_now, and those the agent has left.
  void dropOldKeepOuts(double t_now);
  // No obstacle closer than clearance, as far as the map is known.
  bool clearOfObstacles(fast_planner::NonUniformBspline & traj, double clearance) const;
  // Smallest distance to a keep-out sphere; infinite without any.
  double keepOutClearance(fast_planner::NonUniformBspline & traj) const;

  /* the body behind the head (body.*) */
  bool body_check_ = false;
  // Null until the robot description tells how many joints there are.
  std::unique_ptr<body_model::BodyModel> body_model_;
  double body_clearance_ = 0.05;
  double body_stop_clearance_ = -0.05;
  double joint_states_timeout_ = 0.5;
  std::mutex joint_mutex_;
  std::optional<body_model::JointAngles> joint_angles_;
  bool joint_angles_missing_ = false;
  rclcpp::Time joint_angles_received_;
  // Own group: the angles must be current while the FSM timer is inside a plan.
  rclcpp::CallbackGroup::SharedPtr joint_group_;
  std::unique_ptr<RobotLayoutSubscription> layout_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  void initBodyCheck();
  void subscribeJointStates(const std::vector<std::string> & names);
  // Nothing without a joint state newer than body.joint_states_timeout.
  std::optional<body_model::JointAngles> jointAngles();
  // Conflicts of the body with the map when the head follows traj from t0 on. Of
  // a trajectory that does not end at the goal, the last metre is left out: it
  // is fixed there, and will be planned again before the robot gets that far.
  // way is where the head goes.
  std::vector<BodyConflict> bodyConflictsOn(
    fast_planner::NonUniformBspline & traj, double t0, bool to_goal, double clearance,
    const body_model::JointAngles & angles, vector<Eigen::Vector3d> & way);
  // Distance to the inflated map, interpolated: the body is moved by less than a
  // voxel at a time.
  double distanceBetweenVoxels(const Eigen::Vector3d & p) const;
  // Spheres that move the trajectory being optimized aside to make room for the
  // body, like keep_outs_ but only for this optimization.
  vector<KeepOut> body_room_;
  // Optimize the trajectory along guide over the window [t_now, t_now +
  // duration], moving it aside where the body comes too close to the map. The
  // result is in traj; returns what is wrong with it, empty if it can be driven.
  // Where there is no room for body.clearance, body_enough [m] will do.
  std::string optimizeAlong(
    double t_now, double duration, const vector<Eigen::Vector3d> & guide, double start_rate,
    double body_enough, fast_planner::NonUniformBspline & traj);
  // Follow traj from t_now on, in place of the window that ends at t_end.
  void followAhead(
    const fast_planner::NonUniformBspline & traj, const rclcpp::Time & time_now, double t_now,
    double t_end);

  /* global trajectory helpers */
  vector<Eigen::Vector3d> buildGlobalWaypoints(const Eigen::Vector3d & start_pos);
  bool buildGuidanceGlobalWaypoints(
    const Eigen::Vector3d & start_pos, vector<Eigen::Vector3d> & points,
    const std::function<bool()> & aborted);
  void insertNonholonomicStartArc(vector<Eigen::Vector3d> & points);
  PolynomialTraj fitGlobalMinSnapTraj(const vector<Eigen::Vector3d> & points);
  void initLocalTrajFromGlobal(const rclcpp::Time & time_now);

  // topology guided optimization

  void findCollisionRange(
    vector<Eigen::Vector3d> & colli_start, vector<Eigen::Vector3d> & colli_end,
    vector<Eigen::Vector3d> & start_pts, vector<Eigen::Vector3d> & end_pts);
  // Arc length from the last point of traj closer than topo_prm.clearance to
  // an obstacle up to its end. Infinity if no point is that close.
  double safeTailLength(fast_planner::NonUniformBspline & traj);

  // Horizontal ESDF update box shrunk by manager.map_margin. Without an ESDF
  // update yet it is invalid and contains everything.
  struct MapBox
  {
    bool valid = false;
    Eigen::Vector2d min = Eigen::Vector2d::Zero();
    Eigen::Vector2d max = Eigen::Vector2d::Zero();
    bool contains(const Eigen::Vector3d & p) const
    {
      return !valid || ((p.head<2>().array() >= min.array()).all() &&
                        (p.head<2>().array() <= max.array()).all());
    }
  };
  MapBox mapBox() const;
  void extendWindowPastCollision(
    double start_t, fast_planner::NonUniformBspline & traj, double & dt, double & duration);
  // Grow the window radius, by at most max_window_extension, until the cut
  // reaches the end of the current local segment.
  void extendWindowToLocalEnd(
    double start_t, fast_planner::NonUniformBspline & traj, double & dt, double & duration);

  // start_rate scales the speed the segment starts at (Hermite optimizer only).
  void optimizeTopoBspline(
    double start_t, double duration, vector<Eigen::Vector3d> guide_path, int traj_id,
    double start_rate);
  // Hermite counterpart of optimizeTopoBspline, writing the same candidate
  // slots. Returns false when the window gives no valid initial guess.
  bool optimizeTopoHermite(
    double start_t, double duration, const vector<Eigen::Vector3d> & guide_path, int traj_id,
    double start_rate);
  // Uniform cubic B-spline through samples of traj at the control-point
  // spacing, with its exact boundary velocity and acceleration. Lets the
  // B-spline based modules downstream consume a Hermite result unchanged.
  fast_planner::NonUniformBspline hermiteToBspline(const QuinticHermiteTraj & traj) const;
  int localCostFunction() const;
  int topoGuideCostFunction() const;
  // Peak |yaw|/|pitch| rate of the position spline, divided by the matching
  // manager limit. 1.0 means the heading already stays inside the limits.
  double headingRateRatio(fast_planner::NonUniformBspline & pos) const;
  Eigen::MatrixXd reparamLocalTraj(double start_t, double radius, double & dt, double & duration);
  Eigen::MatrixXd reparamLocalTraj(double start_t, double duration, int seg_num, double & dt);

  // Returns the index of the chosen candidate in plan_data_.topo_traj_pos2_.
  int selectBestTraj(fast_planner::NonUniformBspline & traj);
  void refineTraj(fast_planner::NonUniformBspline & best_traj, double & time_inc);
  void reparamBspline(
    fast_planner::NonUniformBspline & bspline, double ratio, Eigen::MatrixXd & ctrl_pts, double & dt,
    double & time_inc);

  // heading planning
  void calcNextYaw(const double & last_yaw, double & yaw);
  // Direction the body axis must take at time t, read off the position traj.
  bool tangentAtTime(double t, double dt, Eigen::Vector3d & dir);
  // Fit a 1-D angle B-spline through sampled angles with fixed boundary states.
  fast_planner::NonUniformBspline fitAngleBspline(
    const vector<Eigen::Vector3d> & waypts, const vector<int> & waypt_idx,
    const Eigen::Vector3d & start_state, const Eigen::Vector3d & end_state, double dt,
    int optimizer_id);

  // !SECTION stable

  // SECTION developing

public:
  typedef unique_ptr<PlanningManager> Ptr;

  // !SECTION
};
}  // namespace amphix

#endif