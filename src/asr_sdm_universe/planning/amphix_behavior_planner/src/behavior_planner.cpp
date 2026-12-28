#include "amphix_behavior_planner/behavior_planner.hpp"

#include <despot/core/globals.h>
#include <despot/solver/despot.h>
#include <despot/util/random.h>
#include <despot/util/seeds.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <streambuf>
#include <string>

namespace amphix::behavior_planner
{

/// DESPOT keeps per-search bound statistics forever; a planner that runs for hours drops them.
class PlannerSolver : public despot::DESPOT
{
public:
  using despot::DESPOT::DESPOT;

  void clearStatistics()
  {
    Initial_upper.clear();
    Initial_lower.clear();
    Final_upper.clear();
    Final_lower.clear();
  }
};

namespace
{

std::atomic<bool> g_planner_alive{false};

/// Sends std::cout to nowhere while alive. HyP-DESPOT prints search statistics on every search.
class CoutSilencer
{
public:
  explicit CoutSilencer(bool enabled) : enabled_(enabled)
  {
    if (enabled_) {
      previous_ = std::cout.rdbuf(&null_);
    }
  }
  ~CoutSilencer()
  {
    if (enabled_) {
      std::cout.rdbuf(previous_);
    }
  }
  CoutSilencer(const CoutSilencer &) = delete;
  CoutSilencer & operator=(const CoutSilencer &) = delete;

private:
  struct NullBuffer : std::streambuf
  {
    int overflow(int c) override { return traits_type::not_eof(c); }
  };

  bool enabled_;
  NullBuffer null_;
  std::streambuf * previous_ = nullptr;
};

void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

void validate(const PlannerParams & p)
{
  require(p.model.step_duration > 0.0, "model.step_duration must be > 0");
  require(p.model.robot.max_speed > 0.0, "robot.max_speed must be > 0");
  require(p.model.robot.acceleration > 0.0, "robot.acceleration must be > 0");
  require(p.model.robot.deceleration > 0.0, "robot.deceleration must be > 0");
  require(
    p.model.robot.front_length >= 0.0 && p.model.robot.rear_length >= 0.0,
    "robot.front_length and rear_length must be >= 0");
  require(
    2 * p.model.body.num_joints + 2 <= VelocityPomdp::kMaxCorners,
    "body.num_joints must be <= " + std::to_string((VelocityPomdp::kMaxCorners - 2) / 2));
  require(p.model.proximity_penalty >= 0.0, "model.proximity_penalty must be >= 0");
  require(p.model.goal_deceleration > 0.0, "model.goal_deceleration must be > 0");
  require(p.model.agent_speed_noise > 0.0, "model.agent_speed_noise must be > 0");
  require(p.model.agent_heading_noise > 0.0, "model.agent_heading_noise must be > 0");
  require(
    p.model.obs_position_resolution > 0.0 && p.model.obs_speed_resolution > 0.0,
    "observation resolutions must be > 0");
  require(p.belief.max_agents >= 0, "belief.max_agents must be >= 0");
  require(p.solver.planning_time > 0.0, "solver.planning_time must be > 0");
  require(p.solver.num_scenarios > 0, "solver.num_scenarios must be > 0");
  require(p.solver.search_depth > 0, "solver.search_depth must be > 0");
  require(p.solver.max_policy_sim_len > 0, "solver.max_policy_sim_len must be > 0");
  require(
    p.solver.discount > 0.0 && p.solver.discount <= 1.0, "solver.discount must be in (0, 1]");
  require(p.max_path_deviation > 0.0, "max_path_deviation must be > 0");
  require(
    std::isfinite(p.command_latency) && p.command_latency >= 0.0, "command_latency must be >= 0");
  require(
    !p.model.steering.enabled ||
    std::hypot(p.model.steering.max_lateral_offset, p.model.steering.max_vertical_offset) <
    p.max_path_deviation,
    "the steering corridor (max_lateral_offset, max_vertical_offset) must lie within "
    "max_path_deviation, or steering drives the robot into OFF_PATH");
}

void configureSolverGlobals(const SolverParams & p)
{
  namespace Globals = despot::Globals;
  // Context-POMDP Controller::InitializeDefaultParameters, CPU only.
  Globals::config.useGPU = false;
  Globals::config.use_multi_thread_ = p.num_threads > 1;
  Globals::config.NUM_THREADS = std::max(p.num_threads, 1);
  Globals::config.time_per_move = p.planning_time;
  Globals::config.num_scenarios = p.num_scenarios;
  Globals::config.search_depth = p.search_depth;
  Globals::config.discount = p.discount;
  Globals::config.max_policy_sim_len = p.max_policy_sim_len;
  Globals::config.pruning_constant = p.pruning_constant;
  Globals::config.exploration_mode = despot::UCT;
  Globals::config.exploration_constant = p.exploration_constant;
  Globals::config.exploration_constant_o = 1.0;
  Globals::config.xi = p.xi;
  Globals::config.root_seed = p.seed;
  Globals::config.silence = true;
  Globals::config.experiment_mode = true;

  despot::Seeds::root_seed(p.seed);
  despot::Random::RANDOM = despot::Random(despot::Seeds::Next());
}

}  // namespace

const char * modeName(DecisionMode mode)
{
  switch (mode) {
    case DecisionMode::kPomdp:
      return "POMDP";
    case DecisionMode::kEmergencyStop:
      return "EMERGENCY_STOP";
    case DecisionMode::kGoalReached:
      return "GOAL_REACHED";
    case DecisionMode::kNoPath:
      return "NO_PATH";
    case DecisionMode::kOffPath:
      return "OFF_PATH";
  }
  return "UNKNOWN";
}

BehaviorPlanner::BehaviorPlanner(const PlannerParams & params)
: params_(params), tracker_(params.model, params.belief), body_model_(params.model.body)
{
  validate(params_);
  if (g_planner_alive.exchange(true)) {
    throw std::logic_error(
      "only one BehaviorPlanner can exist per process (HyP-DESPOT keeps global state)");
  }
  try {
    configureSolverGlobals(params_.solver);
    model_ = std::make_unique<VelocityPomdp>(params_.model);
    leaf_bound_.reset(model_->CreateParticleLowerBound("DEFAULT"));
    lower_bound_.reset(model_->CreateRolloutPolicy(leaf_bound_.get()));
    upper_bound_.reset(model_->CreateScenarioUpperBound("DEFAULT", "DEFAULT"));
    CoutSilencer silence(params_.solver.quiet);
    solver_ =
      std::make_unique<PlannerSolver>(model_.get(), lower_bound_.get(), upper_bound_.get());
  } catch (...) {
    g_planner_alive = false;
    throw;
  }
}

BehaviorPlanner::~BehaviorPlanner()
{
  {
    CoutSilencer silence(params_.solver.quiet);
    solver_.reset();
  }
  g_planner_alive = false;
}

void BehaviorPlanner::setPath(const std::vector<Vec3> & points, const std::vector<double> & times)
{
  path_ = ReferencePath(points, times);
  has_progress_hint_ = false;
}

ReferencePath::Projection BehaviorPlanner::projectRobot(const Vec3 & position)
{
  ReferencePath::Projection best = path_.project(position);
  if (has_progress_hint_) {
    // Prefer the stretch around the last progress, so that a path that passes the same place
    // twice does not make the progress jump.
    const double ahead = 1.0 + 3.0 * params_.model.robot.max_speed * params_.model.step_duration;
    const ReferencePath::Projection local =
      path_.project(position, progress_hint_ - 1.0, progress_hint_ + ahead);
    if (local.distance <= best.distance + 0.3) {
      best = local;
    }
  }
  progress_hint_ = best.s;
  has_progress_hint_ = true;
  return best;
}

void BehaviorPlanner::updateTrace(const Vec3 & position)
{
  constexpr double kSpacing = 0.05;  // [m] above the noise of a standing robot's odometry
  constexpr double kJump = 1.0;      // [m] between two cycles: the robot has been put elsewhere
  if (!trace_.empty() && (position - trace_.front()).norm() > kJump) {
    trace_.clear();
  }
  if (trace_.empty() || (position - trace_.front()).norm() > kSpacing) {
    trace_.push_front(position);
  }
  // Longer than the body: the path may start behind the head, by what it has driven since.
  const double needed = 2.0 * params_.model.robot.rear_length + kJump;
  double length = 0.0;
  for (std::size_t i = 1; i < trace_.size(); ++i) {
    length += (trace_[i] - trace_[i - 1]).norm();
    if (length > needed) {
      trace_.resize(i + 1);
    }
  }
  if (path_.size() < 2) {
    return;
  }

  // The part of it before the start of the path: from the closest point on, but none in front.
  const Vec3 & start = path_.points().front();
  const Vec3 tangent = path_.tangentAt(0.0);
  std::size_t first = 0;
  for (std::size_t i = 1; i < trace_.size(); ++i) {
    if ((trace_[i] - start).squaredNorm() < (trace_[first] - start).squaredNorm()) {
      first = i;
    }
  }
  while (first < trace_.size() && (trace_[first] - start).dot(tangent) > 0.0) {
    ++first;
  }
  path_.setHistory(std::vector<Vec3>(trace_.begin() + first, trace_.end()));
}

void BehaviorPlanner::finish(Decision & decision, const VelocityState * robot)
{
  const RobotParams & rp = params_.model.robot;
  const double dt = params_.model.step_duration;
  decision.start_speed = robot != nullptr ? robot->speed : decision.current_speed;
  decision.acceleration = model_->acceleration(decision.action);
  decision.target_speed = std::clamp(
    decision.start_speed + decision.acceleration * dt, 0.0, rp.max_speed);
  // A trajectory that is getting faster would be held back by a target at the present speed.
  if (robot != nullptr && decision.action == VelocityPomdp::kKeep &&
    model_->followsTrajectory(*robot))
  {
    decision.target_speed = std::min(decision.start_speed + rp.acceleration * dt, rp.max_speed);
  }
  // The model counts such a speed as stopped, which cannot crash. Commanded as it is, the robot
  // would creep into the agent it stopped for.
  if (decision.target_speed <= params_.model.stop_speed) {
    decision.target_speed = 0.0;
  }
  if (decision.mode == DecisionMode::kEmergencyStop || decision.mode == DecisionMode::kNoPath ||
    decision.mode == DecisionMode::kOffPath)
  {
    decision.target_speed = 0.0;
  }
  // Only the search steers; the safety checks go straight.
  if (decision.mode != DecisionMode::kPomdp || !model_->steeringEnabled()) {
    decision.steering = VelocityPomdp::kCenter;
  }
  if (decision.mode == DecisionMode::kGoalReached) {
    last_command_.reset();
  } else {
    last_command_ = Command{decision.target_speed, decision.steering};
  }

  decision.target_lateral_offset = decision.lateral_offset;
  decision.target_vertical_offset = decision.vertical_offset;
  decision.target_yaw_offset = decision.yaw_offset;
  decision.target_pitch_offset = decision.pitch_offset;
  decision.yaw_rate = 0.0;
  decision.pitch_rate = 0.0;
  if (robot == nullptr || !model_->steeringEnabled()) {
    return;
  }
  // Where the action takes the robot by the end of the period, as the model predicts it.
  VelocityState next = *robot;
  next.num_agents = 0;
  model_->stepRobot(next, VelocityPomdp::encodeAction(decision.action, decision.steering));
  decision.target_lateral_offset = next.lateral_offset;
  decision.target_vertical_offset = next.vertical_offset;
  decision.target_yaw_offset = next.yaw_offset;
  decision.target_pitch_offset = next.pitch_offset;
  decision.yaw_rate = (next.yaw_offset - robot->yaw_offset) / dt;
  decision.pitch_rate = (next.pitch_offset - robot->pitch_offset) / dt;
}

bool BehaviorPlanner::startsInCollision(const VelocityState & robot) const
{
  // Below this an intention is about what belief smoothing leaves to a refuted one.
  constexpr double kNegligible = 0.05;
  const PlanningContext & ctx = model_->context();
  if (robot.speed <= params_.model.stop_speed) {
    return false;
  }
  for (std::size_t i = 0; i < ctx.agents.size(); ++i) {
    std::vector<int> intentions(ctx.agents.size(), 0);
    for (std::size_t k = 0; k < ctx.agents[i].intentions.size(); ++k) {
      if (ctx.agents[i].probabilities[k] < kNegligible) {
        continue;
      }
      intentions[i] = static_cast<int>(k);
      VelocityState state;
      model_->initState(state, intentions);
      if (model_->proximity(state, static_cast<int>(i)) >= Proximity::kInFront) {
        return true;
      }
    }
  }
  return false;
}

Decision BehaviorPlanner::plan(
  const RobotObservation & robot, const std::vector<AgentObservation> & agents, double stamp)
{
  Decision decision;
  decision.current_speed = std::max(robot.speed, 0.0);
  decision.path_length = path_.length();
  ++cycle_;
  start_context_.reset();

  // Keep the beliefs current even when the robot cannot move.
  tracker_.update(agents, stamp);
  updateTrace(robot.position);

  if (path_.size() < 2) {
    decision.mode = DecisionMode::kNoPath;
    decision.action = VelocityPomdp::kDecelerate;
    finish(decision, nullptr);
    return decision;
  }

  const ReferencePath::Projection projection = projectRobot(robot.position);
  decision.progress = projection.s;
  decision.lateral_error = projection.distance;
  if (projection.distance > params_.max_path_deviation) {
    decision.mode = DecisionMode::kOffPath;
    decision.action = VelocityPomdp::kDecelerate;
    finish(decision, nullptr);
    return decision;
  }

  auto context = std::make_shared<PlanningContext>();
  context->path = path_;
  context->robot_progress = projection.s;
  context->robot_speed = decision.current_speed;
  if (model_->steeringEnabled()) {
    const ReferencePath::Frame frame = path_.frameAt(projection.s);
    const Vec3 rel = robot.position - projection.point;
    context->robot_lateral_offset = rel.dot(frame.left);
    context->robot_vertical_offset = rel.dot(frame.up);
    if (robot.heading.norm() > 1e-6) {
      const Vec3 heading = robot.heading.normalized();
      context->robot_yaw_offset =
        std::atan2(heading.dot(frame.left), heading.dot(frame.tangent));
      context->robot_pitch_offset = std::asin(std::clamp(heading.dot(frame.up), -1.0, 1.0));
    }
  }
  if (!model_->steeringEnabled() && robot.joint_angles.size() == body_model_.numAngles()) {
    context->body = predictBody(
      body_model_, path_, projection.s,
      BodyPose{robot.position - projection.point, robot.heading, robot.joint_angles});
  }
  decision.jointed_body = context->body != nullptr;
  decision.lateral_offset = context->robot_lateral_offset;
  decision.vertical_offset = context->robot_vertical_offset;
  decision.yaw_offset = context->robot_yaw_offset;
  decision.pitch_offset = context->robot_pitch_offset;
  context->agents = tracker_.nearestAgents(robot.position);
  decision.num_agents = static_cast<int>(context->agents.size());
  model_->setContext(context);
  last_context_ = context;

  // Safety checks on the observed state (Context-POMDP WorldSimulator::ExecuteAction).
  VelocityState now;
  model_->initState(now, {});
  const ModelParams & mp = params_.model;
  if (model_->inCollision(now)) {
    decision.mode = DecisionMode::kEmergencyStop;
    decision.action = VelocityPomdp::kDecelerate;
    finish(decision, &now);
    return decision;
  }
  if (mp.stop_at_path_end && projection.s >= path_.length() - mp.goal_tolerance) {
    decision.mode = DecisionMode::kGoalReached;
    decision.action =
      decision.current_speed > mp.stop_speed ? VelocityPomdp::kDecelerate : VelocityPomdp::kKeep;
    finish(decision, &now);
    return decision;
  }

  // The search takes most of a control period, and the robot and agents move on meanwhile.
  // Decide from where they will be when the command takes effect: a command for the observed
  // state would come late by that much.
  VelocityState start = now;
  start_context_ = context;
  if (params_.command_latency > 0.0) {
    const Command command =
      last_command_.value_or(Command{now.speed, VelocityPomdp::kCenter});
    model_->continueCommand(
      start, command.target_speed, command.steering, params_.command_latency);
    auto ahead = std::make_shared<PlanningContext>(*context);
    ahead->robot_progress = start.progress;
    ahead->robot_speed = start.speed;
    ahead->robot_lateral_offset = start.lateral_offset;
    ahead->robot_vertical_offset = start.vertical_offset;
    ahead->robot_yaw_offset = start.yaw_offset;
    ahead->robot_pitch_offset = start.pitch_offset;
    ahead->agent_lead_time = params_.command_latency;
    model_->setContext(ahead);
    start_context_ = ahead;

    if (startsInCollision(start)) {
      // Too late to stay out of the collision zone. Every action of the search would crash in
      // its first step at the same cost, and the penalty on braking would decide against it.
      decision.mode = DecisionMode::kPomdp;
      decision.action = VelocityPomdp::kDecelerate;
      finish(decision, &start);
      return decision;
    }
  }

  IntentionBelief belief(model_.get(), params_.solver.seed + cycle_);
  solver_->belief(&belief);
  const auto search_start = std::chrono::steady_clock::now();
  despot::ValuedAction best;
  {
    CoutSilencer silence(params_.solver.quiet);
    best = solver_->Search();
  }
  decision.search_time =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - search_start).count();
  solver_->belief(nullptr);
  solver_->clearStatistics();

  decision.mode = DecisionMode::kPomdp;
  const despot::ACT_TYPE action = best.action >= 0 && best.action < model_->NumActions() ?
    best.action : VelocityPomdp::kDecelerate;
  decision.action = VelocityPomdp::speedOf(action);
  decision.steering = VelocityPomdp::steeringOf(action);
  decision.value = best.value;
  finish(decision, &start);
  return decision;
}

}  // namespace amphix::behavior_planner
