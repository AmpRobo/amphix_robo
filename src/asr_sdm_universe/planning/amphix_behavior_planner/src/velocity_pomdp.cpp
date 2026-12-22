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

namespace amphix::behavior_planner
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

/// Keep the current speed and heading until the robot has to brake for the closest threat
/// (an agent in its way, one that could walk into it, or the end of the path), then brake to a
/// stop and stay there. Context-POMDP's car brakes at once (ContextPomdpParticleLowerBound); that
/// values every leaf as "stopped for good", which erases what a swerve gains: the robot that went
/// around would drive on, the one that waited would still wait.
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
    const double dt = p.step_duration;
    const double v = state.speed;

    // Steps until the closest threat could reach the robot. The robot goes straight on, keeping
    // its heading: an agent in that line closes at both speeds, one beside it has to walk into
    // the line first.
    const Vec3 center = model_->robotPosition(state);
    const Vec3 heading = model_->robotHeading(state);
    double contact_steps = std::numeric_limits<double>::infinity();
    for (int i = 0; i < state.num_agents; ++i) {
      const AgentState & agent = state.agents[i];
      const Vec3 rel = agent.position - center;
      const double along = rel.dot(heading);
      if (along <= 0.0) {
        continue;  // behind the robot
      }
      const double collision_distance = p.robot.radius + agent.radius + p.collision_margin;
      const double lateral = (rel - along * heading).norm();
      double gap = 0.0;
      double closing_speed = 0.0;
      if (lateral < collision_distance) {
        gap = std::max(model_->clearance(state, i), 0.0);
        closing_speed = agent.speed + v;
      } else {
        gap = lateral - collision_distance;
        closing_speed = agent.speed;
      }
      if (closing_speed > 1e-5) {
        contact_steps = std::min(contact_steps, gap / (closing_speed * dt));
      }
    }
    if (p.stop_at_path_end && v > p.stop_speed) {
      const double remaining =
        std::max(model_->context().path.length() + p.goal_tolerance - state.progress, 0.0);
      contact_steps = std::min(contact_steps, remaining / (v * dt));
    }

    const int dec_step = static_cast<int>(std::round(v / p.robot.deceleration / dt));
    const double cruise_steps =
      std::isinf(contact_steps) ? 0.0 : std::max(std::floor(contact_steps) - dec_step, 0.0);

    // Rewards once stopped, where cruising and braking leave the robot (at the path end, the goal).
    VelocityState stopped = state;
    stopped.speed = 0.0;
    if (!std::isinf(contact_steps) && contact_steps >= dec_step) {
      const double travel = v * dt * cruise_steps + 0.5 * v * v / p.robot.deceleration;
      stopped.progress += travel * std::cos(state.yaw_offset) * std::cos(state.pitch_offset);
    }
    const double stay_reward = model_->reachedGoal(stopped) ? 0.0 :
      model_->speedReward(stopped) + model_->offsetReward(stopped);
    const double brake_reward = model_->actionPenalty(VelocityPomdp::kDecelerate) + stay_reward;

    if (contact_steps < dec_step) {
      // Cannot stop in time: brake into the crash.
      double value = model_->crashPenalty(v);
      for (int step = 0, n = static_cast<int>(std::ceil(contact_steps)); step < n; ++step) {
        value = brake_reward + gamma * value;
      }
      return ValuedAction(VelocityPomdp::kDecelerate, State::Weight(particles) * value);
    }

    const double cruise_reward = model_->speedReward(state) + model_->offsetReward(state);
    if (std::isinf(contact_steps)) {
      // Nothing to brake for.
      return ValuedAction(
        VelocityPomdp::kKeep, State::Weight(particles) * cruise_reward / (1.0 - gamma));
    }
    double tail = stay_reward / (1.0 - gamma);
    for (int step = 0; step < dec_step; ++step) {
      tail = brake_reward + gamma * tail;
    }
    const double gamma_n = std::pow(gamma, cruise_steps);
    const double value = cruise_reward * (1.0 - gamma_n) / (1.0 - gamma) + gamma_n * tail;
    const int action = cruise_steps > 0.0 ? VelocityPomdp::kKeep : VelocityPomdp::kDecelerate;
    return ValuedAction(action, State::Weight(particles) * value);
  }

private:
  const VelocityPomdp * model_;
};

/// Free road: track the reference speed as fast as the acceleration limits allow, on the path,
/// no action or offset costs.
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
      << " offset=(" << lateral_offset << ", " << vertical_offset << ") heading=(" << yaw_offset
      << ", " << pitch_offset << ") agents=" << num_agents;
  for (int i = 0; i < num_agents; ++i) {
    const AgentState & a = agents[i];
    out << " [" << a.context_index << ": (" << a.position.x() << ", " << a.position.y() << ", "
        << a.position.z() << ") v=" << a.speed << " intention=" << a.intention << "]";
  }
  return out.str();
}

namespace
{

// Indexed by Steering.
constexpr int kYawDirection[VelocityPomdp::kNumSteerings] = {0, 1, 0, -1, 1, -1, 1, 0, -1};
constexpr int kPitchDirection[VelocityPomdp::kNumSteerings] = {0, 1, 1, 1, 0, 0, -1, -1, -1};
constexpr const char * kSteeringName[VelocityPomdp::kNumSteerings] = {
  "CENTER", "UP_LEFT", "UP", "UP_RIGHT", "LEFT", "RIGHT", "DOWN_LEFT", "DOWN", "DOWN_RIGHT"};
// Indexed by [pitch direction + 1][yaw direction + 1].
constexpr int kSteeringFor[3][3] = {
  {VelocityPomdp::kDownRight, VelocityPomdp::kDown, VelocityPomdp::kDownLeft},
  {VelocityPomdp::kRight, VelocityPomdp::kCenter, VelocityPomdp::kLeft},
  {VelocityPomdp::kUpRight, VelocityPomdp::kUp, VelocityPomdp::kUpLeft},
};

int sign(double value) { return (value > 0.0) - (value < 0.0); }

}  // namespace

int VelocityPomdp::yawDirection(int steering)
{
  return steering >= 0 && steering < kNumSteerings ? kYawDirection[steering] : 0;
}

int VelocityPomdp::pitchDirection(int steering)
{
  return steering >= 0 && steering < kNumSteerings ? kPitchDirection[steering] : 0;
}

int VelocityPomdp::steeringFor(int yaw_direction, int pitch_direction)
{
  return kSteeringFor[std::clamp(pitch_direction, -1, 1) + 1][std::clamp(yaw_direction, -1, 1) + 1];
}

const char * VelocityPomdp::actionName(int action)
{
  switch (speedOf(action)) {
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

const char * VelocityPomdp::steeringName(int steering)
{
  return steering >= 0 && steering < kNumSteerings ? kSteeringName[steering] : "UNKNOWN";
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
  const SteeringParams & sp = params_.steering;
  if (sp.enabled) {
    if (sp.max_yaw_rate <= 0.0 || sp.max_pitch_rate <= 0.0 || sp.max_curvature <= 0.0) {
      throw std::invalid_argument("steering rate and curvature limits must be positive");
    }
    if (sp.max_yaw_offset < 0.0 || sp.max_yaw_offset >= 0.5 * M_PI ||
      sp.max_pitch_offset < 0.0 || sp.max_pitch_offset >= 0.5 * M_PI)
    {
      throw std::invalid_argument("steering heading offsets must be in [0, pi/2)");
    }
    if (sp.max_lateral_offset < 0.0 || sp.max_vertical_offset < 0.0) {
      throw std::invalid_argument("steering corridor offsets must be >= 0");
    }
    if (sp.obs_heading_resolution <= 0.0 || sp.policy_return_distance <= 0.0 ||
      sp.policy_avoid_distance < 0.0)
    {
      throw std::invalid_argument(
        "steering obs_heading_resolution and policy_return_distance must be > 0");
    }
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
  const bool steering = steeringEnabled();
  const SteeringParams & sp = params_.steering;
  state.lateral_offset = steering ?
    std::clamp(ctx.robot_lateral_offset, -sp.max_lateral_offset, sp.max_lateral_offset) : 0.0;
  state.vertical_offset = steering ?
    std::clamp(ctx.robot_vertical_offset, -sp.max_vertical_offset, sp.max_vertical_offset) : 0.0;
  state.yaw_offset = steering ?
    std::clamp(ctx.robot_yaw_offset, -sp.max_yaw_offset, sp.max_yaw_offset) : 0.0;
  state.pitch_offset = steering ?
    std::clamp(ctx.robot_pitch_offset, -sp.max_pitch_offset, sp.max_pitch_offset) : 0.0;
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
    if (ctx.agent_lead_time > 0.0) {
      moveAgent(agent, agent.speed, 0.0, ctx.agent_lead_time);
    }
  }
}

double VelocityPomdp::acceleration(int action) const
{
  switch (speedOf(action)) {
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

double VelocityPomdp::maxYawRate(double speed) const
{
  return std::min(params_.steering.max_yaw_rate, params_.steering.max_curvature * speed);
}

double VelocityPomdp::maxPitchRate(double speed) const
{
  return std::min(params_.steering.max_pitch_rate, params_.steering.max_curvature * speed);
}

void VelocityPomdp::stepRobot(VelocityState & state, int action) const
{
  const double dt = params_.step_duration;
  const double a = acceleration(action);
  const double v0 = state.speed;
  double v1 = v0 + a * dt;
  double distance = 0.0;
  if (v1 <= 0.0) {
    // Stops within the step.
    distance = a < 0.0 ? 0.5 * v0 * v0 / -a : 0.0;
    v1 = 0.0;
  } else {
    v1 = std::min(v1, params_.robot.max_speed);
    distance = 0.5 * (v0 + v1) * dt;
  }
  state.speed = v1;
  moveRobot(state, distance, steeringOf(action), dt);
}

void VelocityPomdp::continueCommand(
  VelocityState & state, double target_speed, int steering, double duration) const
{
  if (duration <= 0.0) {
    return;
  }
  const double v0 = state.speed;
  const double v1 = std::clamp(target_speed, 0.0, params_.robot.max_speed);
  const double rate = v1 < v0 ? params_.robot.deceleration : params_.robot.acceleration;
  const double ramp = std::min(std::abs(v1 - v0) / rate, duration);
  state.speed = v1 < v0 ? std::max(v0 - rate * ramp, v1) : std::min(v0 + rate * ramp, v1);
  const double distance = 0.5 * (v0 + state.speed) * ramp + state.speed * (duration - ramp);
  moveRobot(state, distance, steering, duration);
}

void VelocityPomdp::moveRobot(
  VelocityState & state, double distance, int steering, double dt) const
{
  if (!steeringEnabled()) {
    state.progress += distance;
    return;
  }

  // Nonholonomic: turn at most max_curvature per metre travelled, and move along the heading.
  const SteeringParams & sp = params_.steering;
  // A corridor of zero width on an axis means that axis does not steer.
  const int yaw_direction = sp.max_lateral_offset > 0.0 ? yawDirection(steering) : 0;
  const int pitch_direction = sp.max_vertical_offset > 0.0 ? pitchDirection(steering) : 0;
  const double mean_speed = distance / dt;
  const double yaw0 = state.yaw_offset;
  const double pitch0 = state.pitch_offset;
  const double yaw1 = std::clamp(
    yaw0 + yaw_direction * maxYawRate(mean_speed) * dt, -sp.max_yaw_offset, sp.max_yaw_offset);
  const double pitch1 = std::clamp(
    pitch0 + pitch_direction * maxPitchRate(mean_speed) * dt, -sp.max_pitch_offset,
    sp.max_pitch_offset);
  const double yaw_mid = 0.5 * (yaw0 + yaw1);
  const double pitch_mid = 0.5 * (pitch0 + pitch1);
  state.progress += distance * std::cos(yaw_mid) * std::cos(pitch_mid);
  state.lateral_offset += distance * std::sin(yaw_mid) * std::cos(pitch_mid);
  state.vertical_offset += distance * std::sin(pitch_mid);
  state.yaw_offset = yaw1;
  state.pitch_offset = pitch1;

  // The corridor stands in for the free space the trajectory planner can use. At its edge the
  // robot is held there, its heading turned back along the path.
  if (std::abs(state.lateral_offset) >= sp.max_lateral_offset) {
    state.lateral_offset =
      std::clamp(state.lateral_offset, -sp.max_lateral_offset, sp.max_lateral_offset);
    if (state.yaw_offset * state.lateral_offset > 0.0) {
      state.yaw_offset = 0.0;
    }
  }
  if (std::abs(state.vertical_offset) >= sp.max_vertical_offset) {
    state.vertical_offset =
      std::clamp(state.vertical_offset, -sp.max_vertical_offset, sp.max_vertical_offset);
    if (state.pitch_offset * state.vertical_offset > 0.0) {
      state.pitch_offset = 0.0;
    }
  }
}

Vec3 VelocityPomdp::robotPosition(const VelocityState & state) const
{
  return context_->path.offsetPoint(state.progress, state.lateral_offset, state.vertical_offset);
}

Vec3 VelocityPomdp::robotHeading(const VelocityState & state) const
{
  const ReferencePath::Frame frame = context_->path.frameAt(state.progress);
  if (state.yaw_offset == 0.0 && state.pitch_offset == 0.0) {
    return frame.tangent;
  }
  const double cp = std::cos(state.pitch_offset);
  return cp * (std::cos(state.yaw_offset) * frame.tangent +
         std::sin(state.yaw_offset) * frame.left) +
         std::sin(state.pitch_offset) * frame.up;
}

void VelocityPomdp::stepAgent(AgentState & agent, double speed_noise, double heading_noise) const
{
  moveAgent(
    agent, std::max(agent.speed + params_.agent_speed_noise * speed_noise, 0.0),
    params_.agent_heading_noise * heading_noise, params_.step_duration);
}

void VelocityPomdp::moveAgent(
  AgentState & agent, double speed, double heading_error, double dt) const
{
  const AgentContext & agent_ctx = context_->agents[agent.context_index];
  if (agent_ctx.intentions.empty()) {
    return;
  }
  const Intention & intention = agent_ctx.intentions[agent.intention];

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
        const double c = std::cos(heading_error);
        const double s = std::sin(heading_error);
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

void VelocityPomdp::robotBody(const VelocityState & state, Vec3 (&body)[3]) const
{
  const ReferencePath & path = context_->path;
  const double along = std::cos(state.yaw_offset) * std::cos(state.pitch_offset);
  const double left = std::sin(state.yaw_offset) * std::cos(state.pitch_offset);
  const double up = std::sin(state.pitch_offset);
  const auto at = [&](double l) {
      return path.offsetPoint(
        state.progress + l * along, state.lateral_offset + l * left,
        state.vertical_offset + l * up);
    };
  body[0] = at(-params_.robot.rear_length);
  body[1] = at(0.0);
  body[2] = at(params_.robot.front_length);
}

double VelocityPomdp::clearance(const VelocityState & state, int agent_index) const
{
  Vec3 body[3];
  robotBody(state, body);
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
  robotBody(state, body);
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

double VelocityPomdp::offsetReward(const VelocityState & state) const
{
  const SteeringParams & sp = params_.steering;
  if (!sp.enabled) {
    return 0.0;
  }
  double reward = 0.0;
  if (sp.max_lateral_offset > 0.0) {
    reward -= sp.lateral_offset_penalty * std::abs(state.lateral_offset) / sp.max_lateral_offset;
  }
  if (sp.max_vertical_offset > 0.0) {
    reward -= sp.vertical_offset_penalty * std::abs(state.vertical_offset) /
      sp.max_vertical_offset;
  }
  return reward;
}

double VelocityPomdp::actionPenalty(int action) const
{
  double penalty = 0.0;
  const int speed = speedOf(action);
  if (speed == kDecelerate) {
    penalty -= params_.decel_penalty;
  } else if (speed == kAccelerate) {
    penalty -= params_.accel_penalty;
  }
  if (steeringEnabled()) {
    const int steering = steeringOf(action);
    penalty -= params_.steering.steering_penalty *
      (std::abs(yawDirection(steering)) + std::abs(pitchDirection(steering)));
  }
  return penalty;
}

double VelocityPomdp::crashPenalty(double speed) const
{
  return params_.crash_penalty * (speed * speed + params_.crash_base_speed_sq);
}

int VelocityPomdp::turnToward(double offset, double target, double rate) const
{
  const double step = rate * params_.step_duration;
  if (step < 1e-6) {
    return 0;  // cannot turn while stopped
  }
  const double diff = target - offset;
  return std::abs(diff) > 0.5 * step ? sign(diff) : 0;
}

int VelocityPomdp::rolloutAction(const VelocityState & state) const
{
  const ModelParams & p = params_;
  const SteeringParams & sp = p.steering;
  const Vec3 center = robotPosition(state);
  const ReferencePath::Frame frame = context_->path.frameAt(state.progress);
  const Vec3 & tangent = frame.tangent;

  // Lateral / vertical velocity of the current heading, and the robot's point on the path.
  const double v = state.speed;
  const double lateral_speed = v * std::sin(state.yaw_offset) * std::cos(state.pitch_offset);
  const double vertical_speed = v * std::sin(state.pitch_offset);
  const Vec3 on_path = context_->path.positionAt(state.progress);

  // Smallest gap along the path to an agent that blocks the robot's corridor, and where the
  // nearest agent in the corridor is across the path from the robot. With steering, an agent
  // the current heading carries the robot clear of by the time it gets there does not block
  // the speed: braking would only take away the speed the robot needs to turn.
  double gap = std::numeric_limits<double>::infinity();
  double blocking_along = std::numeric_limits<double>::infinity();
  Vec3 blocking_across = Vec3::Zero();
  double blocking_distance = 0.0;
  for (int i = 0; i < state.num_agents; ++i) {
    const AgentState & agent = state.agents[i];
    const Vec3 rel = agent.position - center;
    const double along = rel.dot(tangent);
    if (along <= 0.0) {
      continue;
    }
    const Vec3 across = rel - along * tangent;
    const double collision_distance = p.robot.radius + agent.radius + p.collision_margin;
    if (across.norm() >= collision_distance + p.policy_lateral_buffer) {
      continue;
    }
    if (along < blocking_along) {
      blocking_along = along;
      blocking_across = across;
      blocking_distance = collision_distance;
    }
    const double agent_gap = along - p.robot.front_length - agent.radius;
    if (sp.enabled && v > p.stop_speed) {
      const double time = std::max(agent_gap, 0.0) / v;
      const Vec3 agent_rel = agent.position - on_path;
      const double lateral = std::clamp(
        state.lateral_offset + lateral_speed * time, -sp.max_lateral_offset,
        sp.max_lateral_offset);
      const double vertical = std::clamp(
        state.vertical_offset + vertical_speed * time, -sp.max_vertical_offset,
        sp.max_vertical_offset);
      if (std::hypot(agent_rel.dot(frame.left) - lateral, agent_rel.dot(frame.up) - vertical) >=
        collision_distance)
      {
        continue;
      }
    }
    gap = std::min(gap, agent_gap);
  }

  const double stopping = v * v / (2.0 * p.robot.deceleration) + v * p.step_duration;
  const double v_ref = referenceSpeed(state.progress);
  double target = v_ref;
  int speed = kKeep;
  const double tolerance = 0.5 * p.robot.acceleration * p.step_duration;
  if (gap < stopping + p.policy_gap_buffer) {
    speed = v > p.stop_speed ? kDecelerate : kKeep;
  } else {
    if (gap < 2.0 * (stopping + p.policy_gap_buffer)) {
      target = 0.5 * v_ref;
    }
    if (v < target - tolerance) {
      speed = kAccelerate;
    } else if (v > target + tolerance) {
      speed = kDecelerate;
    }
  }
  if (!sp.enabled) {
    return speed;
  }

  // Steering around the nearest agent in the corridor: once beside it, hold the course; while
  // already turning to a side the corridor leaves room to pass on, keep turning that way.
  // The rollout does not start a swerve itself. Started on behalf of every action, it would make
  // waiting one more step look as good as turning now, and the search would put the turn off
  // until it is too late. Otherwise, back to the path.
  double yaw_target = 0.0;
  double pitch_target = 0.0;
  bool avoiding = false;
  if (blocking_along < sp.policy_avoid_distance + p.robot.front_length) {
    const double agent_left = blocking_across.dot(frame.left);
    const double agent_up = blocking_across.dot(frame.up);
    const double heading_left = std::sin(state.yaw_offset) * std::cos(state.pitch_offset);
    const double heading_up = std::sin(state.pitch_offset);
    const double heading_across = std::hypot(heading_left, heading_up);
    if (std::hypot(agent_left, agent_up) >= blocking_distance) {
      avoiding = true;  // passing beside it: straight on along the path
    } else if (heading_across > 1e-6) {
      const double to_left = heading_left / heading_across;
      const double to_up = heading_up / heading_across;
      // Offset that clears the agent on this side, and whether the corridor has it.
      const double shift =
        std::max(agent_left * to_left + agent_up * to_up + blocking_distance, 0.0);
      if (std::abs(state.lateral_offset + shift * to_left) <= sp.max_lateral_offset + 1e-9 &&
        std::abs(state.vertical_offset + shift * to_up) <= sp.max_vertical_offset + 1e-9)
      {
        avoiding = true;
        yaw_target = sp.max_yaw_offset * to_left;
        pitch_target = sp.max_pitch_offset * to_up;
      }
    }
  }
  if (!avoiding) {
    yaw_target = std::clamp(
      std::atan(-state.lateral_offset / sp.policy_return_distance), -sp.max_yaw_offset,
      sp.max_yaw_offset);
    pitch_target = std::clamp(
      std::atan(-state.vertical_offset / sp.policy_return_distance), -sp.max_pitch_offset,
      sp.max_pitch_offset);
  }
  const int yaw = sp.max_lateral_offset > 0.0 ?
    turnToward(state.yaw_offset, yaw_target, maxYawRate(v)) : 0;
  const int pitch = sp.max_vertical_offset > 0.0 ?
    turnToward(state.pitch_offset, pitch_target, maxPitchRate(v)) : 0;
  return encodeAction(speed, steeringFor(yaw, pitch));
}

OBS_TYPE VelocityPomdp::observe(const VelocityState & state) const
{
  std::uint64_t seed = 0;
  hashCombine(seed, discretize(state.progress, params_.obs_position_resolution));
  hashCombine(seed, discretize(state.speed + 1e-5, params_.obs_speed_resolution));
  if (steeringEnabled()) {
    const double heading_resolution = params_.steering.obs_heading_resolution;
    hashCombine(seed, discretize(state.lateral_offset, params_.obs_position_resolution));
    hashCombine(seed, discretize(state.vertical_offset, params_.obs_position_resolution));
    hashCombine(seed, discretize(state.yaw_offset, heading_resolution));
    hashCombine(seed, discretize(state.pitch_offset, heading_resolution));
  }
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
  reward = actionPenalty(action) + speedReward(state) + offsetReward(state);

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

}  // namespace amphix::behavior_planner
