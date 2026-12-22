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

#include <asr_sdm_planning_msgs/msg/trajectory_clock.hpp>
#include <nav_msgs/msg/path.hpp>

#include <functional>
#include <mutex>
#include <optional>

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

  // Now, on the time line of the trajectories (start_time_, global_start_time_).
  // Wall time, unless a behavior planner sets the speed: then the clock that
  // traj_server advances, more slowly while the robot is held back. Its last
  // tick is returned as is, so it is never ahead of traj_server.
  rclcpp::Time trajNow();
  // False until traj_server's clock is known.
  bool trajClockReady();
  // header.stamp of the current reference path, zero without a behavior planner.
  const builtin_interfaces::msg::Time & referenceStamp() const { return reference_stamp_; }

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
  // Own group: ticks must arrive while the FSM timer is inside a plan.
  rclcpp::CallbackGroup::SharedPtr traj_clock_group_;
  rclcpp::Subscription<asr_sdm_planning_msgs::msg::TrajectoryClock>::SharedPtr traj_clock_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_path_pub_;
  builtin_interfaces::msg::Time reference_stamp_;
  void initBehaviorInterface();
  // Publish what the robot is going to follow from trajectory time start_t [s]
  // since global_start_time_ to the goal, detours around obstacles included.
  void publishReferencePath(double start_t);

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

  void optimizeTopoBspline(
    double start_t, double duration, vector<Eigen::Vector3d> guide_path, int traj_id);
  // Hermite counterpart of optimizeTopoBspline, writing the same candidate
  // slots. Returns false when the window gives no valid initial guess.
  bool optimizeTopoHermite(
    double start_t, double duration, const vector<Eigen::Vector3d> & guide_path, int traj_id);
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