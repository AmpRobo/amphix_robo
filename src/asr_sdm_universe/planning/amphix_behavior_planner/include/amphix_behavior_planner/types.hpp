#pragma once

/// Parameters, planner inputs and the per-cycle planning context. No ROS dependency.
///
/// Parameter names follow Context-POMDP's ModelParams where there is a counterpart
/// (VEL_MAX -> robot.max_speed, ACC_SPEED -> robot.acceleration, CRASH_PENALTY -> crash_penalty, ...).

#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "amphix_behavior_planner/body_prediction.hpp"
#include "amphix_behavior_planner/reference_path.hpp"

namespace amphix::behavior_planner
{

/// Upper limit on the agents kept in one POMDP state (Context-POMDP: N_PED_IN = 20).
constexpr int kMaxAgents = 20;

struct RobotParams
{
  double max_speed = 0.4;     ///< [m/s] speed limit and reference speed (VEL_MAX)
  double acceleration = 0.3;  ///< [m/s^2] ACCELERATE action (ACC_SPEED)
  double deceleration = 0.4;  ///< [m/s^2] DECELERATE action (ACC_SPEED)
  /// The reference point is the odometry frame, in the head. The rest of the body follows it.
  double front_length = 0.1;  ///< [m] reference point to nose (CAR_FRONT)
  double rear_length = 1.1;   ///< [m] reference point to tail, along the body (CAR_REAR)
  /// [m] half width of the body (0.05), and what its axis may be off by. With the joint angles
  /// known that is up to 0.025 in the simulation, by the prediction and the tracking of the head;
  /// the rest is for slip. Without them, a body that strays further from the path is not covered.
  double radius = 0.1;
};

/// Steering: nine heading-rate actions relative to the reference path (left / center / right yaw
/// rate times up / center / down pitch rate), searched jointly with the three speed actions.
/// The robot is nonholonomic: it moves along its heading and turns only while moving, at most
/// max_curvature * speed. Its lateral and vertical offsets from the path follow from the heading.
/// Context-POMDP steers the car with 15 steering angles; here the heading is kept relative to the
/// path, so "center" keeps the current heading offset and the path itself turns the robot.
struct SteeringParams
{
  bool enabled = true;               ///< false: speed only, the robot stays on the path
  double max_yaw_rate = 0.2;         ///< [rad/s] LEFT / RIGHT, at most that of planning_manager
  double max_pitch_rate = 0.2;       ///< [rad/s] UP / DOWN, at most that of planning_manager
  double max_curvature = 1.0;        ///< [1/m] turn rate <= max_curvature * speed
  double max_yaw_offset = 0.5;       ///< [rad] heading offset from the path tangent, horizontal
  double max_pitch_offset = 0.35;    ///< [rad] heading offset from the path tangent, vertical
  double max_lateral_offset = 1.0;   ///< [m] corridor half width around the path
  double max_vertical_offset = 0.5;  ///< [m] corridor half height around the path
  double lateral_offset_penalty = 0.3;   ///< reward -penalty * |lateral| / max_lateral_offset
  double vertical_offset_penalty = 0.3;  ///< reward -penalty * |vertical| / max_vertical_offset
  double steering_penalty = 0.05;    ///< cost per turning axis (yaw, pitch) of an action
  double obs_heading_resolution = 0.1;   ///< [rad] observation bins of the heading offsets
  double policy_return_distance = 2.0;   ///< [m] rollout: heading back to the path over this
  double policy_avoid_distance = 3.0;    ///< [m] rollout: swerve from blocking agents this close
};

struct ModelParams
{
  RobotParams robot;
  /// Joints of the robot, and how they follow the head.
  body_model::BodyModelParams body;
  SteeringParams steering;

  /// [s] duration of one POMDP step and of one planning cycle (1 / CONTROL_FREQ).
  double step_duration = 1.0 / 3.0;

  // Reward (Context-POMDP).
  double crash_penalty = -1000.0;     ///< scaled by (v^2 + crash_base_speed_sq) (CRASH_PENALTY)
  double crash_base_speed_sq = 0.5;   ///< [m^2/s^2] (REWARD_BASE_CRASH_VEL)
  double speed_reward_factor = 0.5;   ///< weight of the speed term (REWARD_FACTOR_VEL)
  double decel_penalty = 0.1;         ///< cost of a DECELERATE action (ActionPenalty)
  double accel_penalty = 0.0;         ///< cost of an ACCELERATE action
  /// Per step with an agent right next to the body; falls to 0 at collision_margin. Makes the
  /// robot wait where the agent will not come close, and pass beside one if it has to.
  double proximity_penalty = 10.0;

  // Collision and path end.
  double collision_margin = 0.35;     ///< [m] kept to agents, beyond robot + agent radii
  bool stop_at_path_end = true;       ///< the path end is a stop line (else: a moving horizon)
  double goal_tolerance = 0.2;        ///< [m] stopping this close to the end reaches the goal
  double goal_deceleration = 0.2;     ///< [m/s^2] braking curve of the reference speed near the end
  double stop_speed = 0.02;           ///< [m/s] at or below this the robot counts as stopped

  // Agent motion noise.
  double agent_speed_noise = 0.2;     ///< [m/s] std dev of agent speed (NOISE_PED_VEL)
  double agent_heading_noise = 0.1 * M_PI;  ///< [rad] std dev of heading (NOISE_GOAL_ANGLE)

  // Observation discretization (POS_RLN, VEL_RLN).
  double obs_position_resolution = 0.4;
  double obs_speed_resolution = 0.1;

  // Rollout (default) policy.
  double policy_lateral_buffer = 0.3;  ///< [m] extra lateral clearance, to steer around agents
  double policy_gap_buffer = 0.5;      ///< [m] gap kept to a blocking agent
};

struct BeliefParams
{
  double constant_velocity_prior = 0.1;  ///< prior of the constant-velocity intention
  double stop_prior = 0.05;              ///< prior of the stop intention
  double smoothing = 0.05;               ///< mixing toward the prior per update (BELIEF_SMOOTHING)
  double agent_timeout = 1.0;            ///< [s] forget agents not seen for this long
  int max_agents = 10;                   ///< closest agents put into the POMDP state
  double max_agent_distance = 15.0;      ///< [m] ignore agents farther than this from the robot
};

struct SolverParams
{
  double planning_time = 0.3;    ///< [s] search time per cycle (time_per_move)
  int num_scenarios = 50;
  int search_depth = 12;
  double discount = 0.95;
  int max_policy_sim_len = 20;
  double pruning_constant = 0.001;
  double exploration_constant = 0.1;
  double xi = 0.97;
  int num_threads = 4;           ///< 0 or 1: single-threaded DESPOT
  unsigned int seed = 42;
  bool quiet = true;             ///< discard the solver's stdout output
};

// ------------------------------------------------------------------------------------------------
// Planner inputs

struct RobotObservation
{
  Vec3 position = Vec3::Zero();
  double speed = 0.0;  ///< [m/s] speed along the path (>= 0)
  /// Body +x axis in the planning frame; zero when unknown (then taken along the path).
  Vec3 heading = Vec3::Zero();
  /// [rad] Yaw and pitch of each joint, from the head backwards (body_model::JointAngles). Empty
  /// when unknown: then the body is taken to lie on the track of the head.
  body_model::JointAngles joint_angles;
};

struct AgentObservation
{
  std::uint64_t id = 0;  ///< stable track id
  Vec3 position = Vec3::Zero();
  Vec3 velocity = Vec3::Zero();
  double radius = 0.3;   ///< [m] bounding-sphere radius
  /// Candidate future paths, e.g. autoware PredictedObject.kinematics.predicted_paths.
  std::vector<ReferencePath> predicted_paths;
  std::vector<double> path_confidences;  ///< same size as predicted_paths
};

// ------------------------------------------------------------------------------------------------
// Planning context: fixed while the solver searches, shared by all particles.

enum class IntentionType : std::uint8_t { kPath = 0, kConstantVelocity = 1, kStop = 2 };

struct Intention
{
  IntentionType type = IntentionType::kConstantVelocity;
  int path_index = -1;          ///< into observation.predicted_paths for kPath
  double start_progress = 0.0;  ///< agent's arc length on that path when the cycle starts
};

struct AgentContext
{
  AgentObservation observation;
  std::vector<Intention> intentions;
  std::vector<double> probabilities;  ///< belief over intentions, same size
};

struct PlanningContext
{
  ReferencePath path;            ///< robot reference path
  double robot_progress = 0.0;   ///< robot arc length on the path
  double robot_speed = 0.0;
  // Robot pose relative to the path frame (ReferencePath::frameAt), zero without steering.
  double robot_lateral_offset = 0.0;   ///< [m] along frame.left
  double robot_vertical_offset = 0.0;  ///< [m] along frame.up
  double robot_yaw_offset = 0.0;       ///< [rad] heading toward frame.left
  double robot_pitch_offset = 0.0;     ///< [rad] heading toward frame.up
  std::vector<AgentContext> agents;  ///< closest first, at most BeliefParams::max_agents
  /// [s] how long after the observation of the agents the robot state above is. Every start
  /// state moves its agents ahead by this much, each under its own intention.
  double agent_lead_time = 0.0;
  /// Shapes of the body along the path, by arc length of the head. Null: the body lies on the path,
  /// and on the track the head came on. Not used with steering, which leaves the path.
  PredictedBodyConstPtr body;
};

using PlanningContextConstPtr = std::shared_ptr<const PlanningContext>;

}  // namespace amphix::behavior_planner
