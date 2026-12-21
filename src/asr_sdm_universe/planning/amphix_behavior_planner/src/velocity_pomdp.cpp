#include "amphix_behavior_planner/velocity_pomdp.hpp"

#include <despot/core/globals.h>
#include <despot/core/particle_belief.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace amphix::velocity_planner
{

namespace
{

using despot::ACT_TYPE;
using despot::OBS_TYPE;
using despot::State;
using despot::ValuedAction;

/// Small deterministic generator seeded from the scenario random number, so a scenario
/// replays the same noise on every visit and Step() needs no shared random state.
class StepRandom
{
public:
  explicit StepRandom(double seed)
  {
    std::memcpy(&state_, &seed, sizeof(state_));
    state_ ^= 0x9E3779B97F4A7C15ULL;
  }

  std::uint64_t next()
  {
    // splitmix64
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  /// Uniform in (0, 1].
  double uniform() { return (static_cast<double>(next() >> 11) + 1.0) * 0x1.0p-53; }

  double gaussian()
  {
    return std::sqrt(-2.0 * std::log(uniform())) * std::cos(2.0 * M_PI * uniform());
  }

private:
  std::uint64_t state_ = 0;
};

void hashCombine(std::uint64_t & seed, std::int64_t value)
{
  seed ^= static_cast<std::uint64_t>(value) + 0x9E3779B97F4A7C15ULL + (seed << 6) + (seed >> 2);
}

std::int64_t discretize(double value, double resolution)
{
  return static_cast<std::int64_t>(std::floor(value / resolution));
}

double distanceToSegment(const Vec3 & p, const Vec3 & a, const Vec3 & b)
{
  const Vec3 ab = b - a;
  const double len_sq = ab.squaredNorm();
  if (len_sq < 1e-12) {
    return (p - a).norm();
  }
  const double t = std::clamp((p - a).dot(ab) / len_sq, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

// ------------------------------------------------------------------------------------------------
// Bounds (Context-POMDP: ContextPomdpParticleLowerBound, ContextPomdpSmartScenarioLowerBound,
// ContextPomdpSmartParticleUpperBound).

/// Decelerate until stopped or hit, then stay stopped forever.
class BrakingLowerBound : public despot::ParticleLowerBound
{
public:
  explicit BrakingLowerBound(const VelocityPomdp * model)
  : despot::ParticleLowerBound(model), model_(model)
  {
  }

  ValuedAction Value(const std::vector<State *> & particles) const override
  {
    const auto & state = static_cast<const VelocityState &>(*particles[0]);
    const ModelParams & p = model_->params();
    const double gamma = despot::Globals::Discount();

    // Steps until the closest agent ahead could reach the robot front.
    const Vec3 center = model_->context().path.positionAt(state.progress);
    const Vec3 tangent = model_->context().path.tangentAt(state.progress);
    int min_step = std::numeric_limits<int>::max();
    for (int i = 0; i < state.num_agents; ++i) {
      const AgentState & agent = state.agents[i];
      const Vec3 rel = agent.position - center;
      if (rel.dot(tangent) <= 0.0) {
        continue;  // behind the robot
      }
      const double closing_speed = agent.speed + state.speed;
      if (closing_speed < 1e-5) {
        continue;
      }
      const double gap = std::max(model_->clearance(state, i), 0.0);
      min_step = std::min(
        min_step, static_cast<int>(std::ceil(gap / (closing_speed * p.step_duration))));
    }

    const int dec_step =
      static_cast<int>(std::round(state.speed / p.robot.deceleration / p.step_duration));
    VelocityState stopped = state;
    stopped.speed = 0.0;
    const double stay_reward = model_->speedReward(stopped);

    double value = dec_step > min_step ? model_->crashPenalty(state.speed)
                                       : stay_reward / (1.0 - gamma);
    const int braking_steps = std::min(dec_step, min_step);
    for (int step = 0; step < braking_steps; ++step) {
      value = model_->actionPenalty(VelocityPomdp::kDecelerate) + stay_reward + gamma * value;
    }
    return ValuedAction(VelocityPomdp::kDecelerate, State::Weight(particles) * value);
  }

private:
  const VelocityPomdp * model_;
};

/// Free road: track the reference speed as fast as the acceleration limits allow, no action costs.
class FreeRoadUpperBound : public despot::ParticleUpperBound
{
public:
  explicit FreeRoadUpperBound(const VelocityPomdp * model) : model_(model) {}

  double Value(const State & s) const override
  {
    VelocityState state;
    state.progress = static_cast<const VelocityState &>(s).progress;
    state.speed = static_cast<const VelocityState &>(s).speed;
    state.num_agents = 0;

    const ModelParams & p = model_->params();
    const double gamma = despot::Globals::Discount();
    const int horizon = std::max(despot::Globals::config.max_policy_sim_len, 1);
    double value = 0.0;
    double discount = 1.0;
    for (int t = 0; t < horizon && !model_->reachedGoal(state); ++t) {
      const double v_ref = model_->referenceSpeed(state.progress);
      const double reward = model_->speedReward(state);
      value += discount * reward;
      discount *= gamma;
      if (std::abs(state.speed - v_ref) < 1e-6 && !p.stop_at_path_end) {
        break;  // stays on the reference speed from here: zero reward
      }
      int action = VelocityPomdp::kKeep;
      if (state.speed < v_ref) {
        action = VelocityPomdp::kAccelerate;
      } else if (state.speed > v_ref) {
        action = VelocityPomdp::kDecelerate;
      }
      model_->stepRobot(state, action);
      // Do not overshoot the reference speed in the bound.
      const double v_ref_next = model_->referenceSpeed(state.progress);
      if ((action == VelocityPomdp::kAccelerate && state.speed > v_ref_next) ||
        (action == VelocityPomdp::kDecelerate && state.speed < v_ref_next))
      {
        state.speed = v_ref_next;
      }
    }
    return value;
  }

private:
  const VelocityPomdp * model_;
};

class RolloutPolicy : public despot::DefaultPolicy
{
public:
  RolloutPolicy(const VelocityPomdp * model, despot::ParticleLowerBound * leaf_bound)
  : despot::DefaultPolicy(model, leaf_bound), model_(model)
  {
  }

  ACT_TYPE Action(
    const std::vector<State *> & particles, despot::RandomStreams &,
    despot::History &) const override
  {
    return model_->rolloutAction(static_cast<const VelocityState &>(*particles[0]));
  }

private:
  const VelocityPomdp * model_;
};

}  // namespace

// ------------------------------------------------------------------------------------------------

std::string VelocityState::text() const
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << "robot s=" << progress << " v=" << speed
      << " agents=" << num_agents;
  for (int i = 0; i < num_agents; ++i) {
    const AgentState & a = agents[i];
    out << " [" << a.context_index << ": (" << a.position.x() << ", " << a.position.y() << ", "
        << a.position.z() << ") v=" << a.speed << " intention=" << a.intention << "]";
  }
  return out.str();
}

const char * VelocityPomdp::actionName(int action)
{
  switch (action) {
    case kKeep:
      return "KEEP";
    case kAccelerate:
      return "ACCELERATE";
    case kDecelerate:
      return "DECELERATE";
    default:
      return "UNKNOWN";
  }
}

VelocityPomdp::VelocityPomdp(const ModelParams & params)
: params_(params), context_(std::make_shared<PlanningContext>())
{
  if (params_.step_duration <= 0.0) {
    throw std::invalid_argument("step_duration must be positive");
  }
  if (params_.robot.max_speed <= 0.0 || params_.robot.acceleration <= 0.0 ||
    params_.robot.deceleration <= 0.0)
  {
    throw std::invalid_argument("max_speed, acceleration and deceleration must be positive");
  }
}

void VelocityPomdp::setContext(PlanningContextConstPtr context)
{
  if (!context) {
    throw std::invalid_argument("null planning context");
  }
  if (static_cast<int>(context->agents.size()) > kMaxAgents) {
    throw std::invalid_argument("planning context has more than kMaxAgents agents");
  }
  context_ = std::move(context);
}

void VelocityPomdp::initState(VelocityState & state, const std::vector<int> & intentions) const
{
  const PlanningContext & ctx = *context_;
  state.progress = ctx.robot_progress;
  state.speed = ctx.robot_speed;
  state.num_agents = static_cast<int>(ctx.agents.size());
  for (int i = 0; i < state.num_agents; ++i) {
    const AgentContext & agent_ctx = ctx.agents[i];
    AgentState & agent = state.agents[i];
    agent.position = agent_ctx.observation.position;
    agent.velocity = agent_ctx.observation.velocity;
    agent.speed = agent_ctx.observation.velocity.norm();
    agent.radius = agent_ctx.observation.radius;
    agent.context_index = i;
    const int num_intentions = static_cast<int>(agent_ctx.intentions.size());
    const int intention = i < static_cast<int>(intentions.size()) ? intentions[i] : 0;
    agent.intention = intention >= 0 && intention < num_intentions ? intention : 0;
    agent.progress = num_intentions == 0 ? 0.0 : agent_ctx.intentions[agent.intention].start_progress;
  }
}

double VelocityPomdp::acceleration(int action) const
{
  switch (action) {
    case kAccelerate:
      return params_.robot.acceleration;
    case kDecelerate:
      return -params_.robot.deceleration;
    default:
      return 0.0;
  }
}

double VelocityPomdp::referenceSpeed(double progress) const
{
  if (!params_.stop_at_path_end) {
    return params_.robot.max_speed;
  }
  const double remaining = std::max(context_->path.length() - progress, 0.0);
  return std::min(params_.robot.max_speed, std::sqrt(2.0 * params_.goal_deceleration * remaining));
}

void VelocityPomdp::stepRobot(VelocityState & state, int action) const
{
  const double dt = params_.step_duration;
  const double a = acceleration(action);
  const double v0 = state.speed;
  double v1 = v0 + a * dt;
  if (v1 <= 0.0) {
    // Stops within the step.
    state.progress += a < 0.0 ? 0.5 * v0 * v0 / -a : 0.0;
    state.speed = 0.0;
    return;
  }
  v1 = std::min(v1, params_.robot.max_speed);
  state.progress += 0.5 * (v0 + v1) * dt;
  state.speed = v1;
}

void VelocityPomdp::stepAgent(AgentState & agent, double speed_noise, double heading_noise) const
{
  const double dt = params_.step_duration;
  const AgentContext & agent_ctx = context_->agents[agent.context_index];
  if (agent_ctx.intentions.empty()) {
    return;
  }
  const Intention & intention = agent_ctx.intentions[agent.intention];
  const double speed = std::max(agent.speed + params_.agent_speed_noise * speed_noise, 0.0);

  switch (intention.type) {
    case IntentionType::kPath: {
        const ReferencePath & path =
          agent_ctx.observation.predicted_paths[intention.path_index];
        agent.progress += speed * dt;
        agent.position = path.positionAt(agent.progress);
        agent.velocity = path.tangentAt(agent.progress) * speed;
        break;
      }
    case IntentionType::kConstantVelocity: {
        const double norm = agent.velocity.norm();
        if (norm < 1e-6) {
          break;
        }
        // Perturb the heading for this step only (Context-POMDP AgentStepCurVel).
        const double angle = params_.agent_heading_noise * heading_noise;
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        const Vec3 & v = agent.velocity;
        const Vec3 dir = Vec3(c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z()) / norm;
        agent.position += dir * speed * dt;
        break;
      }
    case IntentionType::kStop:
      agent.velocity.setZero();
      break;
  }
}

void VelocityPomdp::robotBody(double progress, Vec3 (&body)[3]) const
{
  const ReferencePath & path = context_->path;
  body[0] = path.positionAt(progress - params_.robot.rear_length);
  body[1] = path.positionAt(progress);
  body[2] = path.positionAt(progress + params_.robot.front_length);
}

double VelocityPomdp::clearance(const VelocityState & state, int agent_index) const
{
  Vec3 body[3];
  robotBody(state.progress, body);
  const AgentState & agent = state.agents[agent_index];
  const double d = std::min(
    distanceToSegment(agent.position, body[0], body[1]),
    distanceToSegment(agent.position, body[1], body[2]));
  return d - params_.robot.radius - agent.radius - params_.collision_margin;
}

bool VelocityPomdp::inCollision(const VelocityState & state, int * agent_index) const
{
  if (state.num_agents == 0) {
    return false;
  }
  Vec3 body[3];
  robotBody(state.progress, body);
  for (int i = 0; i < state.num_agents; ++i) {
    const AgentState & agent = state.agents[i];
    const double d = std::min(
      distanceToSegment(agent.position, body[0], body[1]),
      distanceToSegment(agent.position, body[1], body[2]));
    if (d < params_.robot.radius + agent.radius + params_.collision_margin) {
      if (agent_index != nullptr) {
        *agent_index = i;
      }
      return true;
    }
  }
  return false;
}

bool VelocityPomdp::reachedGoal(const VelocityState & state) const
{
  return params_.stop_at_path_end &&
         state.progress >= context_->path.length() - params_.goal_tolerance &&
         state.speed <= params_.stop_speed;
}

bool VelocityPomdp::overshotPathEnd(const VelocityState & state) const
{
  return params_.stop_at_path_end &&
         state.progress > context_->path.length() + params_.goal_tolerance;
}

double VelocityPomdp::speedReward(const VelocityState & state) const
{
  // Context-POMDP MovementPenalty: REWARD_FACTOR_VEL * (v - VEL_MAX) / VEL_MAX, here measured
  // against the reference speed so that the robot is not pushed past the end of the path.
  return -params_.speed_reward_factor * std::abs(state.speed - referenceSpeed(state.progress)) /
         params_.robot.max_speed;
}

double VelocityPomdp::actionPenalty(int action) const
{
  if (action == kDecelerate) {
    return -params_.decel_penalty;
  }
  if (action == kAccelerate) {
    return -params_.accel_penalty;
  }
  return 0.0;
}

double VelocityPomdp::crashPenalty(double speed) const
{
  return params_.crash_penalty * (speed * speed + params_.crash_base_speed_sq);
}

int VelocityPomdp::rolloutAction(const VelocityState & state) const
{
  const ModelParams & p = params_;
  const Vec3 center = context_->path.positionAt(state.progress);
  const Vec3 tangent = context_->path.tangentAt(state.progress);

  // Smallest gap along the path to an agent that blocks the robot's corridor.
  double gap = std::numeric_limits<double>::infinity();
  for (int i = 0; i < state.num_agents; ++i) {
    const AgentState & agent = state.agents[i];
    const Vec3 rel = agent.position - center;
    const double along = rel.dot(tangent);
    if (along <= 0.0) {
      continue;
    }
    const double lateral = (rel - along * tangent).norm();
    const double corridor =
      p.robot.radius + agent.radius + p.collision_margin + p.policy_lateral_buffer;
    if (lateral < corridor) {
      gap = std::min(gap, along - p.robot.front_length - agent.radius);
    }
  }

  const double v = state.speed;
  const double stopping = v * v / (2.0 * p.robot.deceleration) + v * p.step_duration;
  const double v_ref = referenceSpeed(state.progress);
  double target = v_ref;
  if (gap < stopping + p.policy_gap_buffer) {
    return v > p.stop_speed ? kDecelerate : kKeep;
  } else if (gap < 2.0 * (stopping + p.policy_gap_buffer)) {
    target = 0.5 * v_ref;
  }

  const double tolerance = 0.5 * p.robot.acceleration * p.step_duration;
  if (v < target - tolerance) {
    return kAccelerate;
  }
  if (v > target + tolerance) {
    return kDecelerate;
  }
  return kKeep;
}

OBS_TYPE VelocityPomdp::observe(const VelocityState & state) const
{
  std::uint64_t seed = 0;
  hashCombine(seed, discretize(state.progress, params_.obs_position_resolution));
  hashCombine(seed, discretize(state.speed + 1e-5, params_.obs_speed_resolution));
  for (int i = 0; i < state.num_agents; ++i) {
    const Vec3 & pos = state.agents[i].position;
    hashCombine(seed, discretize(pos.x(), params_.obs_position_resolution));
    hashCombine(seed, discretize(pos.y(), params_.obs_position_resolution));
    hashCombine(seed, discretize(pos.z(), params_.obs_position_resolution));
  }
  return seed;
}

bool VelocityPomdp::Step(
  State & s, double random_num, ACT_TYPE action, double & reward, OBS_TYPE & obs) const
{
  auto & state = static_cast<VelocityState &>(s);
  reward = actionPenalty(action) + speedReward(state);

  const double speed_before = state.speed;
  stepRobot(state, action);
  StepRandom rng(random_num);
  for (int i = 0; i < state.num_agents; ++i) {
    const double speed_noise = rng.gaussian();
    const double heading_noise = rng.gaussian();
    stepAgent(state.agents[i], speed_noise, heading_noise);
  }
  obs = observe(state);

  // Only a moving robot causes a collision (Context-POMDP: car.vel > 0.001).
  const double impact_speed = std::max(speed_before, state.speed);
  if (impact_speed > params_.stop_speed && (inCollision(state) || overshotPathEnd(state))) {
    reward += crashPenalty(impact_speed);
    return true;
  }
  return reachedGoal(state);
}

int VelocityPomdp::NumObservations() const
{
  // Observations are hashes; only the GPU solver needs a count.
  return std::numeric_limits<int>::max();
}

double VelocityPomdp::ObsProb(OBS_TYPE obs, const State & state, ACT_TYPE) const
{
  return obs == observe(static_cast<const VelocityState &>(state)) ? 1.0 : 0.0;
}

despot::Belief * VelocityPomdp::InitialBelief(const State * start, std::string) const
{
  if (start == nullptr) {
    return nullptr;
  }
  return new despot::ParticleBelief({Copy(start)}, this);
}

ValuedAction VelocityPomdp::GetBestAction() const
{
  return ValuedAction(kDecelerate, -params_.speed_reward_factor - params_.decel_penalty);
}

despot::ParticleUpperBound * VelocityPomdp::CreateParticleUpperBound(std::string) const
{
  return new FreeRoadUpperBound(this);
}

despot::ScenarioUpperBound * VelocityPomdp::CreateScenarioUpperBound(
  std::string, std::string particle_bound_name) const
{
  return CreateParticleUpperBound(particle_bound_name);
}

despot::ParticleLowerBound * VelocityPomdp::CreateParticleLowerBound(std::string) const
{
  return new BrakingLowerBound(this);
}

despot::ScenarioLowerBound * VelocityPomdp::CreateScenarioLowerBound(
  std::string, std::string particle_bound_name) const
{
  return CreateRolloutPolicy(CreateParticleLowerBound(particle_bound_name));
}

despot::ScenarioLowerBound * VelocityPomdp::CreateRolloutPolicy(
  despot::ParticleLowerBound * leaf_bound) const
{
  return new RolloutPolicy(this, leaf_bound);
}

void VelocityPomdp::PrintState(const State & state, std::ostream & out) const
{
  out << state.text() << std::endl;
}

void VelocityPomdp::PrintObs(const State &, OBS_TYPE obs, std::ostream & out) const
{
  out << "obs " << obs << std::endl;
}

void VelocityPomdp::PrintAction(ACT_TYPE action, std::ostream & out) const
{
  out << actionName(action) << std::endl;
}

void VelocityPomdp::PrintBelief(const despot::Belief & belief, std::ostream & out) const
{
  out << belief.text() << std::endl;
}

State * VelocityPomdp::Allocate(int state_id, double weight) const
{
  VelocityState * state = memory_pool_.Allocate();
  state->state_id = state_id;
  state->weight = weight;
  return state;
}

State * VelocityPomdp::Copy(const State * particle) const
{
  VelocityState * state = memory_pool_.Allocate();
  *state = *static_cast<const VelocityState *>(particle);
  state->SetAllocated();
  return state;
}

void VelocityPomdp::Free(State * particle) const
{
  memory_pool_.Free(static_cast<VelocityState *>(particle));
}

int VelocityPomdp::NumActiveParticles() const
{
  return memory_pool_.num_allocated();
}

}  // namespace amphix::velocity_planner
