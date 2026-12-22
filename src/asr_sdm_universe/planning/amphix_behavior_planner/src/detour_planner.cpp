#include "amphix_behavior_planner/detour_planner.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <utility>

#include "amphix_behavior_planner/intention_belief.hpp"

namespace amphix::behavior_planner
{

namespace
{

constexpr double kSampleSpacing = 0.1;  // [m] along the paths that are simulated
/// Lengths of the ramps to try, relative to the tightest turns at full speed. The gentlest shape
/// that fits the corridor is used; the shorter ones have to be driven more slowly.
constexpr double kRampSlacks[] = {1.2, 0.9, 0.6};
/// Agents are taken into account up to this many lookaheads ahead, so that one detour can pass
/// the next agent too instead of coming back in front of it.
constexpr double kSightFactor = 2.0;

ModelParams speedOnly(ModelParams params)
{
  params.steering.enabled = false;
  return params;
}

/// Unit vector (left, up) of a steering side.
std::pair<double, double> direction(int side)
{
  const double left = VelocityPomdp::yawDirection(side);
  const double up = VelocityPomdp::pitchDirection(side);
  const double norm = std::hypot(left, up);
  return norm > 0.0 ? std::make_pair(left / norm, up / norm) : std::make_pair(0.0, 0.0);
}

/// Distance along the path that two opposite arcs of `radius` need to move sideways by `offset`.
double rampLength(double offset, double radius)
{
  return offset < 2.0 * radius ? std::sqrt(4.0 * radius * offset - offset * offset) :
         2.0 * radius;
}

double blend(double t)
{
  return 0.5 * (1.0 - std::cos(M_PI * std::clamp(t, 0.0, 1.0)));
}

int mostLikely(const AgentContext & agent)
{
  const auto it = std::max_element(agent.probabilities.begin(), agent.probabilities.end());
  return static_cast<int>(std::distance(agent.probabilities.begin(), it));
}

}  // namespace

// ------------------------------------------------------------------------------------------------
// Corridor

Corridor::Bounds Corridor::at(double s) const
{
  if (bounds.empty()) {
    return Bounds{};
  }
  const int last = static_cast<int>(bounds.size()) - 1;
  const double x = spacing > 0.0 ? (s - start) / spacing : 0.0;
  const double clamped = std::clamp(x, 0.0, static_cast<double>(last));
  const Bounds & a = bounds[static_cast<int>(std::floor(clamped))];
  const Bounds & b = bounds[static_cast<int>(std::ceil(clamped))];
  return Bounds{
    std::min(a.left, b.left), std::min(a.right, b.right), std::min(a.up, b.up),
    std::min(a.down, b.down)};
}

bool Corridor::fits(double s, double lateral, double vertical) const
{
  const Bounds b = at(s);
  constexpr double kTolerance = 1e-6;
  return lateral <= b.left + kTolerance && -lateral <= b.right + kTolerance &&
         vertical <= b.up + kTolerance && -vertical <= b.down + kTolerance;
}

// ------------------------------------------------------------------------------------------------
// DetourPlanner

/// A path to drive along, sampled, with what it costs to be there.
struct DetourPlanner::Track
{
  std::vector<Vec3> points;
  std::vector<double> arc;          ///< [m] arc length of each point
  std::vector<double> offset_cost;  ///< per step
  std::vector<double> speed_cap;    ///< [m/s] the turns allow
  double start = 0.0;               ///< [m] arc length of the robot

  std::size_t indexAt(double s) const
  {
    const auto it = std::upper_bound(arc.begin(), arc.end(), s);
    return it == arc.begin() ? 0 : static_cast<std::size_t>(it - arc.begin()) - 1;
  }
};

DetourPlanner::DetourPlanner(
  const ModelParams & model, const DetourParams & params, double discount, unsigned int seed)
: model_params_(speedOnly(model)), params_(params), discount_(discount), seed_(seed),
  model_(model_params_)
{
  if (params_.lookahead <= 0.0 || params_.min_turn_radius <= 0.0 || params_.clearance < 0.0 ||
    params_.horizon <= 0.0 || params_.num_scenarios < 1 || params_.commit_cycles < 1)
  {
    throw std::invalid_argument(
      "detour lookahead, min_turn_radius, horizon, num_scenarios and commit_cycles must be > 0, "
      "clearance >= 0");
  }
  const SteeringParams & sp = model_params_.steering;
  if (sp.max_yaw_rate <= 0.0 || sp.max_pitch_rate <= 0.0) {
    throw std::invalid_argument("detours need steering.max_yaw_rate and max_pitch_rate > 0");
  }
}

void DetourPlanner::reset()
{
  pending_side_ = VelocityPomdp::kCenter;
  pending_cycles_ = 0;
}

std::vector<DetourPlanner::Obstacle> DetourPlanner::slowAgents(const PlanningContext & start) const
{
  std::vector<Obstacle> obstacles;
  const RobotParams & rp = model_params_.robot;
  const double s0 = start.robot_progress;
  const double s_max = s0 + kSightFactor * params_.lookahead;
  for (const AgentContext & agent : start.agents) {
    const AgentObservation & obs = agent.observation;
    if (obs.velocity.norm() > params_.max_agent_speed || agent.intentions.empty()) {
      continue;
    }
    const Intention & intention = agent.intentions[mostLikely(agent)];
    const Vec3 now = IntentionTracker::predict(obs, intention, start.agent_lead_time);
    const auto add = [&](const Vec3 & p) {
        const ReferencePath::Projection at = start.path.project(p, s0, s_max);
        // Behind the robot, or not beside the stretch ahead of it.
        if (at.s <= s0 || at.s > s_max) {
          return at.s;
        }
        const ReferencePath::Frame frame = start.path.frameAt(at.s);
        const Vec3 rel = p - at.point;
        obstacles.push_back(
          Obstacle{at.s, rel.dot(frame.left), rel.dot(frame.up),
            rp.radius + obs.radius + model_params_.collision_margin, p});
        return at.s;
      };
    const double s = add(now);
    // Even a slow agent is somewhere else by the time the robot gets there.
    const double arrival = std::max(s - s0, 0.0) / std::max(start.robot_speed, 0.5 * rp.max_speed);
    const Vec3 then =
      IntentionTracker::predict(obs, intention, start.agent_lead_time + arrival);
    if ((then - now).norm() > 0.05) {
      add(then);
    }
  }
  return obstacles;
}

bool DetourPlanner::blocks(const PlanningContext & start, const Obstacle & agent) const
{
  return agent.s <= start.robot_progress + params_.lookahead &&
         std::hypot(agent.lateral, agent.vertical) < agent.radius;
}

std::optional<Detour> DetourPlanner::makeDetour(
  const PlanningContext & start, const Corridor & corridor, int side) const
{
  if (VelocityPomdp::yawDirection(side) == 0 && VelocityPomdp::pitchDirection(side) == 0) {
    return std::nullopt;
  }
  const std::vector<Obstacle> agents = slowAgents(start);
  constexpr int kNum = static_cast<int>(std::size(kRampSlacks));
  for (int shortened = 0; shortened <= 2 * (kNum - 1); ++shortened) {
    for (int out = std::max(0, shortened - kNum + 1); out <= std::min(shortened, kNum - 1); ++out) {
      std::optional<Detour> detour = shapeDetour(
        start, corridor, side, agents, kRampSlacks[out], kRampSlacks[shortened - out]);
      if (detour) {
        return detour;
      }
    }
  }
  return std::nullopt;
}

std::optional<Detour> DetourPlanner::shapeDetour(
  const PlanningContext & start, const Corridor & corridor, int side,
  const std::vector<Obstacle> & agents, double slack_out, double slack_back) const
{
  const auto [left, up] = direction(side);
  std::vector<bool> passed(agents.size(), false);
  const SteeringParams & sp = model_params_.steering;
  const double full_speed_radius =
    model_params_.robot.max_speed / std::min(sp.max_yaw_rate, sp.max_pitch_rate);
  const double s0 = start.robot_progress;

  // Start from what is on the path. Moving aside may run into an agent beside it, which then has
  // to be passed as well.
  bool blocked = false;
  for (std::size_t i = 0; i < agents.size(); ++i) {
    passed[i] = blocks(start, agents[i]);
    blocked = blocked || passed[i];
  }
  if (!blocked) {
    return std::nullopt;
  }

  Detour detour;
  detour.side = side;
  double s_first = 0.0;
  double s_last = 0.0;
  double ramp_up = 0.0;
  double ramp_down = 0.0;
  const auto offsetAt = [&](double s) {
      return detour.offset *
             (s < s_first ? blend((s - s_first + ramp_up) / ramp_up) :
             s > s_last ? blend((s_last + ramp_down - s) / ramp_down) : 1.0);
    };
  for (bool settled = false; !settled; ) {
    s_first = std::numeric_limits<double>::infinity();
    s_last = -s_first;
    detour.offset = 0.0;
    for (std::size_t i = 0; i < agents.size(); ++i) {
      if (!passed[i]) {
        continue;
      }
      const Obstacle & a = agents[i];
      const double along_side = a.lateral * left + a.vertical * up;
      const double across = a.lateral * up - a.vertical * left;
      const double distance = a.radius + params_.clearance;
      const double needed =
        along_side + std::sqrt(std::max(distance * distance - across * across, 0.0));
      detour.offset = std::max(detour.offset, needed);
      s_first = std::min(s_first, a.s);
      s_last = std::max(s_last, a.s);
    }
    // The path only has to be all the way out where it is beside the agent: it turns less
    // sharply than the circle it has to stay out of, unless it turns tighter than that circle.
    const double before = s_first - s0;
    const double after = start.path.length() - s_last;
    const double full_speed = rampLength(detour.offset, full_speed_radius);
    const double tightest = rampLength(detour.offset, params_.min_turn_radius);
    if (std::min(before, after) < tightest) {
      return std::nullopt;  // no room to turn out, or to come back before the end of the path
    }
    ramp_up = std::clamp(slack_out * full_speed, tightest, before);
    ramp_down = std::clamp(slack_back * full_speed, tightest, after);

    settled = true;
    for (std::size_t i = 0; i < agents.size(); ++i) {
      const double d = offsetAt(agents[i].s);
      if (!passed[i] && agents[i].s < s_last + ramp_down &&
        std::hypot(agents[i].lateral - d * left, agents[i].vertical - d * up) < agents[i].radius)
      {
        passed[i] = true;
        settled = false;
      }
    }
  }

  const double s_end = s_last + ramp_down;
  const int steps = std::max(1, static_cast<int>(std::ceil((s_end - s0) / kSampleSpacing)));
  for (int k = 0; k <= steps; ++k) {
    const double s = s0 + (s_end - s0) * k / steps;
    const double d = offsetAt(s);
    if (!corridor.fits(s, d * left, d * up)) {
      return std::nullopt;
    }
    detour.guide.push_back(start.path.offsetPoint(s, d * left, d * up));
  }
  for (std::size_t i = 0; i < agents.size(); ++i) {
    // An agent further on that is in the way there is for a later detour.
    if (passed[i] || std::hypot(agents[i].lateral, agents[i].vertical) >= agents[i].radius) {
      detour.keep_out.push_back(agents[i].position);
      detour.keep_out_radius.push_back(agents[i].radius);
    }
  }
  return detour;
}

DetourPlanner::Track DetourPlanner::trackOf(
  const PlanningContext & start, const Detour * detour) const
{
  const RobotParams & rp = model_params_.robot;
  const SteeringParams & sp = model_params_.steering;
  const double s0 = start.robot_progress;
  const double length = start.path.length();
  Track track;
  const auto add = [&](const Vec3 & p, double cost) {
      if (!track.points.empty()) {
        const double step = (p - track.points.back()).norm();
        if (step < 1e-6) {
          return;
        }
        track.arc.push_back(track.arc.back() + step);
      } else {
        track.arc.push_back(0.0);
      }
      track.points.push_back(p);
      track.offset_cost.push_back(cost);
      track.speed_cap.push_back(rp.max_speed);
    };

  for (double s = std::max(s0 - rp.rear_length, 0.0); s < s0; s += kSampleSpacing) {
    add(start.path.positionAt(s), 0.0);
  }
  double s_rest = s0;
  if (detour != nullptr) {
    const auto [left, up] = direction(detour->side);
    const std::size_t first = track.points.size();
    for (std::size_t k = 0; k < detour->guide.size(); ++k) {
      const Vec3 & p = detour->guide[k];
      const ReferencePath::Projection at =
        start.path.project(p, s_rest - kSampleSpacing, s_rest + 3.0 * kSampleSpacing);
      s_rest = std::max(s_rest, at.s);
      double cost = 0.0;
      if (sp.max_lateral_offset > 0.0) {
        cost += sp.lateral_offset_penalty * std::abs(at.distance * left) / sp.max_lateral_offset;
      }
      if (sp.max_vertical_offset > 0.0) {
        cost += sp.vertical_offset_penalty * std::abs(at.distance * up) / sp.max_vertical_offset;
      }
      add(p, cost);
    }
    // Turning at the rate limit, a tight guide has to be driven slowly.
    const double rate = std::min(sp.max_yaw_rate, sp.max_pitch_rate);
    for (std::size_t k = first + 2; k + 2 < track.points.size(); ++k) {
      const Vec3 a = track.points[k] - track.points[k - 2];
      const Vec3 b = track.points[k + 2] - track.points[k];
      const double angle = std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0));
      if (angle > 1e-6) {
        const double radius = 0.5 * (a.norm() + b.norm()) / angle;
        track.speed_cap[k] = std::clamp(rate * radius, 0.25 * rp.max_speed, rp.max_speed);
      }
    }
  }
  for (double s = s_rest + kSampleSpacing; s < length; s += kSampleSpacing) {
    add(start.path.positionAt(s), 0.0);
  }
  add(start.path.positionAt(length), 0.0);
  track.start = s0 - std::max(s0 - rp.rear_length, 0.0);
  return track;
}

double DetourPlanner::value(const PlanningContext & start, const Track & track)
{
  auto context = std::make_shared<PlanningContext>(start);
  context->path = ReferencePath(track.points);
  context->robot_progress = track.start;
  model_.setContext(context);

  const ModelParams & p = model_params_;
  const RobotParams & rp = p.robot;
  const int steps = static_cast<int>(std::ceil(params_.horizon / p.step_duration));
  const double tolerance = 0.5 * rp.acceleration * p.step_duration;
  const std::size_t last = track.points.size() - 1;

  double total = 0.0;
  for (int scenario = 0; scenario < params_.num_scenarios; ++scenario) {
    // The same intentions and noise for every manoeuvre of a cycle, so that they compare.
    std::mt19937 rng(seed_ + 7919U * cycle_ + static_cast<unsigned int>(scenario));
    std::normal_distribution<double> gaussian;
    std::vector<int> intentions;
    for (const AgentContext & agent : start.agents) {
      std::discrete_distribution<int> draw(agent.probabilities.begin(), agent.probabilities.end());
      intentions.push_back(draw(rng));
    }
    VelocityState state;
    model_.initState(state, intentions);

    /// Whether an agent is within the collision distance of a point of the track.
    const auto taken = [&](std::size_t k) {
        for (int i = 0; i < state.num_agents; ++i) {
          const double distance = rp.radius + state.agents[i].radius + p.collision_margin;
          if ((track.points[k] - state.agents[i].position).squaredNorm() < distance * distance) {
            return true;
          }
        }
        return false;
      };

    double discount = 1.0;
    for (int step = 0; step < steps && !model_.reachedGoal(state); ++step) {
      // Free distance in front of the body along the track. This is the rollout policy of the
      // POMDP, except that it looks along the path instead of straight ahead.
      const double v = state.speed;
      const double stopping = v * v / (2.0 * rp.deceleration) + v * p.step_duration;
      const double keep = stopping + p.policy_gap_buffer;
      const double front = state.progress + rp.front_length;
      double gap = std::numeric_limits<double>::infinity();
      for (std::size_t k = track.indexAt(state.progress);
        k <= last && track.arc[k] <= front + 2.0 * keep; ++k)
      {
        if (taken(k)) {
          gap = std::max(track.arc[k] - front, 0.0);
          break;
        }
      }
      const std::size_t here = track.indexAt(state.progress);
      double target = std::min(model_.referenceSpeed(state.progress), track.speed_cap[here]);
      int action = VelocityPomdp::kKeep;
      if (gap < keep) {
        action = v > p.stop_speed ? VelocityPomdp::kDecelerate : VelocityPomdp::kKeep;
      } else {
        if (gap < 2.0 * keep) {
          target = std::min(target, 0.5 * rp.max_speed);
        }
        if (v < target - tolerance) {
          action = VelocityPomdp::kAccelerate;
        } else if (v > target + tolerance) {
          action = VelocityPomdp::kDecelerate;
        }
      }

      total += discount *
        (model_.actionPenalty(action) + model_.speedReward(state) - track.offset_cost[here]);
      model_.stepRobot(state, action);
      for (int i = 0; i < state.num_agents; ++i) {
        const double speed_noise = gaussian(rng);
        const double heading_noise = gaussian(rng);
        model_.stepAgent(state.agents[i], speed_noise, heading_noise);
      }

      const double impact_speed = std::max(v, state.speed);
      if (impact_speed > p.stop_speed) {
        bool crash = false;
        for (std::size_t k = track.indexAt(state.progress - rp.rear_length);
          k <= last && track.arc[k] <= state.progress + rp.front_length && !crash; ++k)
        {
          crash = taken(k);
        }
        if (crash) {
          total += discount * model_.crashPenalty(impact_speed);
          break;
        }
      }
      discount *= discount_;
    }
  }
  return total / params_.num_scenarios;
}

std::optional<Detour> DetourPlanner::plan(
  const PlanningContext & start, const Corridor & corridor, std::uint32_t closed_sides)
{
  ++cycle_;
  status_ = Status{};
  if (start.path.size() < 2) {
    reset();
    return std::nullopt;
  }
  for (const Obstacle & agent : slowAgents(start)) {
    status_.blocked = status_.blocked || blocks(start, agent);
  }
  if (!status_.blocked) {
    reset();
    return std::nullopt;
  }

  status_.stay_value = value(start, trackOf(start, nullptr));
  std::optional<Detour> best;
  double best_rating = -std::numeric_limits<double>::infinity();
  for (int side = 1; side < VelocityPomdp::kNumSteerings; ++side) {
    if (closed_sides & (1U << side)) {
      continue;
    }
    std::optional<Detour> detour = makeDetour(start, corridor, side);
    if (!detour) {
      continue;
    }
    const double worth = value(start, trackOf(start, &*detour));
    // Stay with the side of the previous cycles unless another is clearly better.
    const double rating = worth + (side == pending_side_ ? params_.value_margin : 0.0);
    if (rating > best_rating) {
      best_rating = rating;
      status_.best_side = side;
      status_.best_value = worth;
      best = std::move(detour);
    }
  }
  if (!best || status_.best_value < status_.stay_value + params_.value_margin) {
    reset();
    return std::nullopt;
  }
  pending_cycles_ = best->side == pending_side_ ? pending_cycles_ + 1 : 1;
  pending_side_ = best->side;
  status_.cycles = pending_cycles_;
  if (pending_cycles_ < params_.commit_cycles) {
    return std::nullopt;
  }
  return best;
}

}  // namespace amphix::behavior_planner
