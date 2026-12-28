#pragma once

/// One planning cycle of the behavior planner, without ROS: belief update, HyP-DESPOT search on
/// the CPU, and the speed command (Context-POMDP Controller::RunStep + WorldSimulator::UpdateCmds).
///
/// HyP-DESPOT keeps its configuration and search queues in globals, so a process can hold only
/// one BehaviorPlanner at a time.

#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include "amphix_behavior_planner/intention_belief.hpp"
#include "amphix_behavior_planner/types.hpp"
#include "amphix_behavior_planner/velocity_pomdp.hpp"

namespace amphix::behavior_planner
{

struct PlannerParams
{
  ModelParams model;
  BeliefParams belief;
  SolverParams solver;
  /// [m] farther than this from the reference path the planner stops the robot.
  double max_path_deviation = 2.0;
  /// [s] from observing the robot and agents to the command taking effect, at least the search
  /// time. The search starts from where they will be by then, the robot still carrying out the
  /// previous command. 0: from the observed state.
  double command_latency = 0.0;
};

/// Matches the MODE_* constants of asr_sdm_planning_msgs/msg/VelocityCommand.
enum class DecisionMode : std::uint8_t
{
  kPomdp = 0,          ///< action chosen by the POMDP search
  kEmergencyStop = 1,  ///< an agent is already inside the collision zone
  kGoalReached = 2,    ///< at the end of the path: brake to a stop
  kNoPath = 3,         ///< no reference path yet
  kOffPath = 4,        ///< robot farther than max_path_deviation from the path
};

const char * modeName(DecisionMode mode);

struct Decision
{
  DecisionMode mode = DecisionMode::kNoPath;
  int action = VelocityPomdp::kDecelerate;   ///< speed part: VelocityPomdp::Action
  int steering = VelocityPomdp::kCenter;     ///< steering part: VelocityPomdp::Steering
  double acceleration = 0.0;    ///< [m/s^2] signed acceleration of the action
  double target_speed = 0.0;    ///< [m/s] speed to reach by the end of this control period
  double current_speed = 0.0;   ///< [m/s] measured speed
  double start_speed = 0.0;     ///< [m/s] speed when the command takes effect (command_latency)
  double progress = 0.0;        ///< [m] robot arc length on the path
  double path_length = 0.0;     ///< [m]
  double lateral_error = 0.0;   ///< [m] distance from the robot to the path

  // Steering, in the path frame at the robot (ReferencePath::frameAt(progress)).
  // Zero when steering is disabled. The targets count from the state when the command takes effect.
  double yaw_rate = 0.0;        ///< [rad/s] heading rate of the action, + left
  double pitch_rate = 0.0;      ///< [rad/s] + up
  double lateral_offset = 0.0;  ///< [m] measured, + left
  double vertical_offset = 0.0; ///< [m] measured, + up
  double yaw_offset = 0.0;      ///< [rad] measured heading offset from the path, + left
  double pitch_offset = 0.0;    ///< [rad] + up
  double target_lateral_offset = 0.0;   ///< [m] after this control period under the action
  double target_vertical_offset = 0.0;  ///< [m]
  double target_yaw_offset = 0.0;       ///< [rad]
  double target_pitch_offset = 0.0;     ///< [rad]
  double value = std::numeric_limits<double>::quiet_NaN();  ///< search value estimate
  double search_time = 0.0;     ///< [s] wall time spent in the search
  int num_agents = 0;           ///< agents in the POMDP state
  bool jointed_body = false;    ///< the shape of the body was known from the joint angles
};

class PlannerSolver;

class BehaviorPlanner
{
public:
  /// Throws std::invalid_argument on bad parameters and std::logic_error if another
  /// BehaviorPlanner exists in this process.
  explicit BehaviorPlanner(const PlannerParams & params);
  ~BehaviorPlanner();

  BehaviorPlanner(const BehaviorPlanner &) = delete;
  BehaviorPlanner & operator=(const BehaviorPlanner &) = delete;

  /// New reference path; the robot is re-projected onto it at the next plan(). `times` [s], one per
  /// point, are those of the trajectory the robot follows: it can be slowed down, not sped up.
  /// Without them the robot is taken to reach max_speed everywhere.
  void setPath(const std::vector<Vec3> & points, const std::vector<double> & times = {});
  const ReferencePath & path() const { return path_; }

  /// One cycle: update the intention beliefs with `agents` observed at `stamp` [s], search,
  /// and return the speed command. Blocks for about SolverParams::planning_time.
  Decision plan(
    const RobotObservation & robot, const std::vector<AgentObservation> & agents, double stamp);

  /// Context the last plan() searched with (robot, agents, intention probabilities).
  PlanningContextConstPtr lastContext() const { return last_context_; }
  /// The same, moved ahead to when the command takes effect: where the search started. Null when
  /// the last plan() decided without a search.
  PlanningContextConstPtr startContext() const { return start_context_; }
  const IntentionTracker & tracker() const { return tracker_; }
  const PlannerParams & params() const { return params_; }

private:
  ReferencePath::Projection projectRobot(const Vec3 & position);
  /// Remember where the head has been, as far back as the body reaches, and lay the body there
  /// where it is still behind the start of the path.
  void updateTrace(const Vec3 & position);
  /// Target speed and steering targets one step ahead of `robot`, the state the command starts
  /// from (null when there is no path to plan on). Remembers the command for the next cycle.
  void finish(Decision & decision, const VelocityState * robot);
  /// True if the moving robot is inside the collision zone of an agent in the start state of the
  /// current context, under an intention that is not negligible.
  bool startsInCollision(const VelocityState & robot) const;

  PlannerParams params_;
  std::unique_ptr<VelocityPomdp> model_;
  std::unique_ptr<despot::ParticleLowerBound> leaf_bound_;
  std::unique_ptr<despot::ScenarioLowerBound> lower_bound_;
  std::unique_ptr<despot::ScenarioUpperBound> upper_bound_;
  std::unique_ptr<PlannerSolver> solver_;
  IntentionTracker tracker_;
  ReferencePath path_;
  bool has_progress_hint_ = false;
  double progress_hint_ = 0.0;
  std::deque<Vec3> trace_;  ///< positions of the head, latest first
  body_model::BodyModel body_model_;
  PlanningContextConstPtr last_context_;
  PlanningContextConstPtr start_context_;
  /// Command the robot carries out while the next one is searched for. Empty when it follows no
  /// speed of ours: before the first command, and at the goal, where the trajectory ends by itself.
  struct Command
  {
    double target_speed;
    int steering;
  };
  std::optional<Command> last_command_;
  unsigned int cycle_ = 0;
};

}  // namespace amphix::behavior_planner
