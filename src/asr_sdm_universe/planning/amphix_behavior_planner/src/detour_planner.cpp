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

constexpr double kStanding = 0.05;  // [m/s] an agent below this stays where it is
/// Standard deviation of the speed of a slow agent, relative to its speed.
constexpr double kNoiseOfSpeed = 0.5;
/// A path is hopeless when it is about this likely to end in a collision.
constexpr double kHopeless = 0.1;
/// The path counts as back on the nominal one this close to it. [m]
constexpr double kOnNominal = 0.05;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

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

Corridor::Offset Corridor::nominalAt(double s) const
{
  if (nominal.empty()) {
    return Offset{};
  }
  const double last = static_cast<double>(nominal.size() - 1);
  const double x = spacing > 0.0 ? std::clamp((s - start) / spacing, 0.0, last) : 0.0;
  const Offset & a = nominal[static_cast<std::size_t>(std::floor(x))];
  const Offset & b = nominal[static_cast<std::size_t>(std::ceil(x))];
  const double t = x - std::floor(x);
  return Offset{a.left + t * (b.left - a.left), a.up + t * (b.up - a.up)};
}

void Corridor::limitTo(double lateral, double vertical)
{
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    const Offset to_nominal = i < nominal.size() ? nominal[i] : Offset{};
    Bounds & b = bounds[i];
    b.left = std::clamp(lateral + to_nominal.left, 0.0, std::max(b.left, 0.0));
    b.right = std::clamp(lateral - to_nominal.left, 0.0, std::max(b.right, 0.0));
    b.up = std::clamp(vertical + to_nominal.up, 0.0, std::max(b.up, 0.0));
    b.down = std::clamp(vertical - to_nominal.up, 0.0, std::max(b.down, 0.0));
  }
}

double Corridor::end() const
{
  return bounds.empty() ? start : start + spacing * static_cast<double>(bounds.size() - 1);
}

// ------------------------------------------------------------------------------------------------
// DetourPlanner

/// A path to drive along, sampled, with what it costs to be there.
struct DetourPlanner::Track
{
  std::vector<Vec3> points;
  std::vector<double> arc;       ///< [m] arc length of each point
  std::vector<double> cost;      ///< per step: off the path, and slower than on it
  std::vector<double> speed;     ///< [m/s] the path and the turns allow
  double start = 0.0;            ///< [m] arc length of the robot

  std::size_t indexAt(double s) const
  {
    const auto it = std::upper_bound(arc.begin(), arc.end(), s);
    return it == arc.begin() ? 0 : static_cast<std::size_t>(it - arc.begin()) - 1;
  }
};

DetourPlanner::DetourPlanner(
  const ModelParams & model, const DetourParams & params, double discount, unsigned int seed)
: model_params_(speedOnly(model)), params_(params), discount_(discount), seed_(seed),
  model_(model_params_), body_model_(model_params_.body)
{
  if (params_.lookahead <= 0.0 || params_.min_turn_radius <= 0.0 || params_.clearance < 0.0 ||
    params_.timing_margin < 0.0 || params_.urgent_margin < 0.0 ||
    params_.urgent_timing_margin < 0.0 || params_.horizon <= 0.0 || params_.num_scenarios < 1 ||
    params_.commit_cycles < 1)
  {
    throw std::invalid_argument(
      "detour lookahead, min_turn_radius, horizon, num_scenarios and commit_cycles must be > 0, "
      "clearance and the margins >= 0");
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

DetourPlanner::Room DetourPlanner::usualRoom() const
{
  return Room{model_params_.collision_margin, params_.clearance, params_.timing_margin};
}

DetourPlanner::Room DetourPlanner::urgentRoom() const
{
  return Room{
    params_.urgent_margin, std::min(params_.urgent_margin, params_.clearance),
    params_.urgent_timing_margin};
}

std::vector<DetourPlanner::Obstacle> DetourPlanner::meetings(
  const PlanningContext & start, const Room & room) const
{
  constexpr double kStep = 0.25;       // [s]
  constexpr double kSlowest = 0.05;    // [m/s] of a robot that is under way
  constexpr double kPatience = 2.0;    // times as long as at full speed, to look ahead for
  const ModelParams & mp = model_params_;
  const RobotParams & rp = mp.robot;
  const double s0 = start.robot_progress;
  const double s_max = s0 + kSightFactor * params_.lookahead;
  const double length = start.path.length();
  const double body = rp.front_length + rp.rear_length;
  const double reach = std::hypot(mp.steering.max_lateral_offset, mp.steering.max_vertical_offset);

  // Where the nose is every kStep when nothing holds the robot back, until the tail is out of sight.
  std::vector<double> nose{s0 + rp.front_length};
  const auto max_steps =
    static_cast<std::size_t>(kPatience * (s_max - s0 + body) / rp.max_speed / kStep);
  for (double v = start.robot_speed; nose.back() < s_max + body && nose.size() < max_steps; ) {
    const double s = nose.back() - rp.front_length;
    v = std::min(
      v + rp.acceleration * kStep,
      std::clamp(start.path.speedLimitAt(s), kSlowest, rp.max_speed));
    const double next = s + v * kStep;
    nose.push_back((mp.stop_at_path_end ? std::min(next, length) : next) + rp.front_length);
  }
  const int last = static_cast<int>(nose.size()) - 1;
  // Where it stands at the end of the path, from this step on.
  const int arrived = static_cast<int>(
    std::lower_bound(nose.begin(), nose.end(), nose.back()) - nose.begin());
  const int slack = static_cast<int>(std::ceil(room.timing / kStep));

  std::vector<Obstacle> obstacles;
  int meeting = 0;
  for (const AgentContext & agent : start.agents) {
    const AgentObservation & obs = agent.observation;
    if (obs.velocity.norm() > params_.max_agent_speed || agent.intentions.empty()) {
      continue;
    }
    const double radius = rp.radius + obs.radius + room.margin;
    const double likely = std::min(
      params_.min_probability,
      *std::max_element(agent.probabilities.begin(), agent.probabilities.end()));
    for (std::size_t k = 0; k < agent.intentions.size(); ++k) {
      if (agent.probabilities[k] < likely) {
        continue;
      }
      const bool stays =
        agent.intentions[k].type == IntentionType::kStop || obs.velocity.norm() < kStanding;
      const std::size_t first = obstacles.size();
      ++meeting;
      bool open_ended = false;
      bool met = false;
      // Whoever comes by later, when the robot is at the goal, is no matter of the way there.
      for (int i = 0; i <= (stays ? 0 : last) && (met || i <= arrived); ++i) {
        met = false;
        const double t = i * kStep;
        const Vec3 p =
          IntentionTracker::predict(obs, agent.intentions[k], start.agent_lead_time + t);
        const ReferencePath::Projection at = start.path.project(p, s0, s_max);
        const ReferencePath::Frame frame = start.path.frameAt(at.s);
        const Vec3 rel = p - at.point;
        const double s = at.s + rel.dot(frame.tangent);  // also beyond the end of the path
        const double lateral = rel.dot(frame.left);
        const double vertical = rel.dot(frame.up);
        if (std::hypot(lateral, vertical) > radius + reach) {
          continue;  // no detour gets there
        }
        // The place of the body closest to it: between the tail, at the latest, and the nose, at
        // the earliest.
        const double beside = stays ? std::min(s, nose.back()) :
          std::clamp(
          s, nose[std::max(i - slack, 0)] - body, nose[std::min(i + slack, last)]);
        const double gap = s - beside;
        if (std::abs(gap) >= radius || beside <= s0) {
          continue;
        }
        met = true;
        open_ended = open_ended || (!stays && (beside > s_max || i == last));
        if (beside > s_max) {
          continue;
        }
        obstacles.push_back(
          Obstacle{
            beside, lateral, vertical, std::sqrt(radius * radius - gap * gap), room.clearance,
            p - gap * frame.tangent, stays ? kInfinity : t + kStep + room.timing,
            meeting, false});
      }
      for (std::size_t i = first; i < obstacles.size(); ++i) {
        obstacles[i].open_ended = open_ended;
      }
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
  return makeDetour(start, corridor, side, meetings(start, usualRoom()));
}

std::optional<Detour> DetourPlanner::makeDetour(
  const PlanningContext & start, const Corridor & corridor, int side,
  const std::vector<Obstacle> & agents) const
{
  if (VelocityPomdp::yawDirection(side) == 0 && VelocityPomdp::pitchDirection(side) == 0) {
    return std::nullopt;
  }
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

  // Of the moments that `in_the_way` holds for, pass those that take the most room: with the agent
  // beside the body. The path is still turning out, or back in, while it takes less.
  const auto pass = [&](const auto & in_the_way) {
      constexpr double kAsMuch = 0.02;  // [m]
      double most = 0.0;
      std::vector<std::size_t> found;
      for (std::size_t i = 0; i < agents.size(); ++i) {
        if (!passed[i] && in_the_way(agents[i])) {
          found.push_back(i);
          most = std::max(most, agents[i].radius);
        }
      }
      for (const std::size_t i : found) {
        passed[i] = agents[i].radius >= most - kAsMuch;
      }
      return !found.empty();
    };
  // Start from what is on the path. Moving aside may run into an agent beside it, which then has
  // to be passed as well.
  if (!pass([&](const Obstacle & a) {return blocks(start, a);})) {
    return std::nullopt;
  }

  // The offset is counted from the nominal path, on which the detour ends. When the path is on a
  // detour already, this one takes its place: on top of it, there would soon be no room left.
  Detour detour;
  detour.side = side;
  double s_first = 0.0;
  double s_last = 0.0;
  double ramp_up = 0.0;
  double ramp_down = 0.0;
  double s_end = 0.0;
  bool to_nominal = true;
  /// From the path to the detour (left, up).
  const auto shiftAt = [&](double s) {
      const double out = blend((s - s_first + ramp_up) / ramp_up);
      const double back = blend((s_last + ramp_down - s) / ramp_down);
      const Corridor::Offset nominal = corridor.nominalAt(s);
      const double to_path = to_nominal ? 1.0 : back;
      return Corridor::Offset{
        out * (to_path * nominal.left + back * detour.offset * left),
        out * (to_path * nominal.up + back * detour.offset * up)};
    };
  std::vector<Corridor::Offset> shifts;  // every kSampleSpacing from the robot to s_end
  for (bool settled = false; !settled; ) {
    s_first = kInfinity;
    s_last = -s_first;
    detour.offset = 0.0;
    for (std::size_t i = 0; i < agents.size(); ++i) {
      if (!passed[i]) {
        continue;
      }
      const Obstacle & a = agents[i];
      if (a.open_ended) {
        return std::nullopt;
      }
      const Corridor::Offset nominal = corridor.nominalAt(a.s);
      const double lateral = a.lateral - nominal.left;
      const double vertical = a.vertical - nominal.up;
      const double along_side = lateral * left + vertical * up;
      const double across = lateral * up - vertical * left;
      const double distance = a.radius + a.clearance;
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
    const auto moved = [&](double s) {
        const Corridor::Offset nominal = corridor.nominalAt(s);
        return std::hypot(nominal.left + detour.offset * left, nominal.up + detour.offset * up);
      };
    /// Length of the ramp for a move sideways, within `room`; nothing if it does not fit.
    const auto ramp = [&](double sideways, double slack, double room) {
        const double tightest =
          std::max(rampLength(sideways, params_.min_turn_radius), kSampleSpacing);
        return room < tightest ? std::nullopt : std::make_optional(
          std::clamp(slack * rampLength(sideways, full_speed_radius), tightest, room));
      };
    const std::optional<double> ramp_out = ramp(moved(s_first), slack_out, before);
    std::optional<double> ramp_back = ramp(detour.offset, slack_back, after);
    if (!ramp_out || !ramp_back) {
      return std::nullopt;  // no room to turn out, or to come back before the end of the path
    }
    // The path gets back to the nominal one by itself. Where that is not in sight yet, the detour
    // comes back to the path instead.
    const double sight = std::min(corridor.end(), start.path.length());
    const auto onNominal = [&](double s) {
        const Corridor::Offset nominal = corridor.nominalAt(s);
        return std::hypot(nominal.left, nominal.up) < kOnNominal;
      };
    s_end = s_last + *ramp_back;
    while (!onNominal(s_end) && s_end < sight) {
      s_end += kSampleSpacing;
    }
    to_nominal = onNominal(s_end);
    if (!to_nominal) {
      ramp_back = ramp(moved(s_last), slack_back, after);
      if (!ramp_back) {
        return std::nullopt;
      }
      s_end = s_last + *ramp_back;
    }
    ramp_up = *ramp_out;
    ramp_down = *ramp_back;

    shifts.clear();
    for (double s = s0; s < s_end; s += kSampleSpacing) {
      shifts.push_back(shiftAt(s));
    }
    // A ramp comes closer to an agent further along than right beside it.
    settled = !pass(
      [&](const Obstacle & a) {
        const double from = std::max(std::ceil((a.s - a.radius - s0) / kSampleSpacing), 0.0);
        for (auto k = static_cast<std::size_t>(from); k < shifts.size(); ++k) {
          const double along = s0 + static_cast<double>(k) * kSampleSpacing - a.s;
          if (along > a.radius) {
            break;
          }
          const double lateral = a.lateral - shifts[k].left;
          const double vertical = a.vertical - shifts[k].up;
          if (along * along + lateral * lateral + vertical * vertical < a.radius * a.radius) {
            return true;
          }
        }
        return false;
      });
  }

  const int steps = std::max(1, static_cast<int>(std::ceil((s_end - s0) / kSampleSpacing)));
  for (int k = 0; k <= steps; ++k) {
    const double s = s0 + (s_end - s0) * k / steps;
    const Corridor::Offset d = shiftAt(s);
    if (!corridor.fits(s, d.left, d.up)) {
      return std::nullopt;
    }
    detour.guide.push_back(start.path.offsetPoint(s, d.left, d.up));
  }
  detour.keep_out_margin = params_.clearance;
  constexpr double kSpacing = 0.2;      // [m] of the spheres an agent moves through, and
  constexpr double kSameRadius = 0.03;  // [m] what they may differ by, for one to stand for both
  for (std::size_t i = 0; i < agents.size(); ++i) {
    const Obstacle & a = agents[i];
    // An agent further on that is in the way there is for a later detour.
    if (a.s >= s_end && std::hypot(a.lateral, a.vertical) < a.radius) {
      continue;
    }
    const bool last_of_agent = i + 1 == agents.size() || agents[i + 1].meeting != a.meeting;
    if (i > 0 && agents[i - 1].meeting == a.meeting && !last_of_agent && !detour.keep_out.empty() &&
      (a.position - detour.keep_out.back()).norm() < kSpacing &&
      std::abs(a.radius - detour.keep_out_radius.back()) < kSameRadius)
    {
      detour.keep_out_until.back() = a.until;
      continue;
    }
    detour.keep_out.push_back(a.position);
    detour.keep_out_radius.push_back(a.radius);
    detour.keep_out_until.push_back(a.until);
  }
  return detour;
}

void DetourPlanner::acceptCloser(Detour & detour) const
{
  const double closer = std::max(model_params_.collision_margin - params_.urgent_margin, 0.0);
  detour.keep_out_margin += closer;
  std::size_t kept = 0;
  for (std::size_t i = 0; i < detour.keep_out.size(); ++i) {
    if (detour.keep_out_radius[i] <= closer) {
      continue;  // in front of the nose or behind the tail by more than that
    }
    detour.keep_out[kept] = detour.keep_out[i];
    detour.keep_out_radius[kept] = detour.keep_out_radius[i] - closer;
    detour.keep_out_until[kept] = detour.keep_out_until[i];
    ++kept;
  }
  detour.keep_out.resize(kept);
  detour.keep_out_radius.resize(kept);
  detour.keep_out_until.resize(kept);
}

DetourPlanner::Track DetourPlanner::trackOf(
  const PlanningContext & start, const Corridor & corridor, const Detour * detour) const
{
  const RobotParams & rp = model_params_.robot;
  const SteeringParams & sp = model_params_.steering;
  constexpr double kSlowest = 0.02;  // [m/s] a trajectory is hardly moving at its very end
  const double s0 = start.robot_progress;
  const double length = start.path.length();
  Track track;
  /// `s`: beside which place of the path the point is.
  const auto add = [&](const Vec3 & p, double s) {
      if (!track.points.empty()) {
        const double step = (p - track.points.back()).norm();
        if (step < 1e-6) {
          return;
        }
        track.arc.push_back(track.arc.back() + step);
      } else {
        track.arc.push_back(0.0);
      }
      const ReferencePath::Frame frame = start.path.frameAt(s);
      const Vec3 rel = p - start.path.positionAt(s);
      const Corridor::Offset nominal = corridor.nominalAt(s);
      double cost = 0.0;
      if (sp.max_lateral_offset > 0.0) {
        cost += sp.lateral_offset_penalty * std::abs(rel.dot(frame.left) - nominal.left) /
          sp.max_lateral_offset;
      }
      if (sp.max_vertical_offset > 0.0) {
        cost += sp.vertical_offset_penalty * std::abs(rel.dot(frame.up) - nominal.up) /
          sp.max_vertical_offset;
      }
      track.points.push_back(p);
      track.cost.push_back(cost);
      track.speed.push_back(std::clamp(start.path.speedLimitAt(s), kSlowest, rp.max_speed));
    };

  // From the tail, also where it is still behind the start of the path.
  for (double s = s0 - rp.rear_length; s < s0; s += kSampleSpacing) {
    add(start.path.positionAt(s), s);
  }
  double s_rest = s0;
  if (detour != nullptr) {
    const std::size_t first = track.points.size();
    for (std::size_t k = 0; k < detour->guide.size(); ++k) {
      const Vec3 & p = detour->guide[k];
      const ReferencePath::Projection at =
        start.path.project(p, s_rest - kSampleSpacing, s_rest + 3.0 * kSampleSpacing);
      s_rest = std::max(s_rest, at.s);
      add(p, at.s);
    }
    // Turning at the rate limit, a tight guide has to be driven slowly. That costs as much as
    // being slower than the path allows.
    const double rate = std::min(sp.max_yaw_rate, sp.max_pitch_rate);
    for (std::size_t k = first + 2; k + 2 < track.points.size(); ++k) {
      const Vec3 a = track.points[k] - track.points[k - 2];
      const Vec3 b = track.points[k + 2] - track.points[k];
      const double angle = std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0));
      if (angle > 1e-6) {
        const double radius = 0.5 * (a.norm() + b.norm()) / angle;
        const double cap = std::clamp(rate * radius, 0.25 * rp.max_speed, rp.max_speed);
        if (cap < track.speed[k]) {
          track.cost[k] += model_params_.speed_reward_factor * (track.speed[k] - cap) / rp.max_speed;
          track.speed[k] = cap;
        }
      }
    }
  }
  for (double s = s_rest + kSampleSpacing; s < length; s += kSampleSpacing) {
    add(start.path.positionAt(s), s);
  }
  add(start.path.positionAt(length), length);
  track.start = rp.rear_length;
  return track;
}

PredictedBodyConstPtr DetourPlanner::bodyAlong(
  const PlanningContext & start, const ReferencePath & path, double progress) const
{
  if (!start.body) {
    return nullptr;
  }
  const double now = start.robot_progress;
  return predictBody(
    body_model_, path, progress,
    BodyPose{Vec3::Zero(), start.body->headAxisAt(now), start.body->anglesAt(now)});
}

double DetourPlanner::value(const PlanningContext & start, const Track & track)
{
  std::vector<double> times(track.points.size(), 0.0);
  for (std::size_t k = 1; k < times.size(); ++k) {
    times[k] =
      times[k - 1] + (track.arc[k] - track.arc[k - 1]) / std::min(track.speed[k - 1], track.speed[k]);
  }
  auto context = std::make_shared<PlanningContext>(start);
  context->path = ReferencePath(track.points, times);
  context->robot_progress = track.start;
  context->body = bodyAlong(start, context->path, track.start);
  model_.setContext(context);
  return std::max(value(track, false), value(track, true));
}

double DetourPlanner::value(const Track & track, bool yield) const
{
  const std::vector<AgentContext> & agents = model_.context().agents;
  const int steps = static_cast<int>(std::ceil(params_.horizon / model_params_.step_duration));

  double total = 0.0;
  for (int scenario = 0; scenario < params_.num_scenarios; ++scenario) {
    // The same intentions and noise for every manoeuvre of a cycle, so that they compare.
    std::mt19937 rng(seed_ + 7919U * cycle_ + static_cast<unsigned int>(scenario));
    std::normal_distribution<double> gaussian;
    std::vector<int> intentions;
    for (const AgentContext & agent : agents) {
      std::discrete_distribution<int> draw(agent.probabilities.begin(), agent.probabilities.end());
      intentions.push_back(draw(rng));
    }
    VelocityState state;
    model_.initState(state, intentions);

    double discount = 1.0;
    for (int step = 0; step < steps && !model_.reachedGoal(state); ++step) {
      const int action = model_.rolloutAction(state, yield);
      const double speed_before = state.speed;
      total += discount * (model_.actionPenalty(action) + model_.speedReward(state) -
        track.cost[track.indexAt(state.progress)]);
      model_.stepRobot(state, action);
      for (int i = 0; i < state.num_agents; ++i) {
        AgentState & agent = state.agents[i];
        // Cut off at standing still, the noise of the search would make a slow agent twice as fast
        // over a whole manoeuvre. One that stands may still start to walk.
        const double most = model_params_.agent_speed_noise;
        const double share =
          agent.speed < kStanding ? 1.0 : std::min(kNoiseOfSpeed * agent.speed / most, 1.0);
        const double speed_noise = share * gaussian(rng);
        const double heading_noise = gaussian(rng);
        model_.stepAgent(agent, speed_noise, heading_noise);
      }
      // As in the search, an agent that runs into the waiting robot counts too.
      bool crash = false;
      total += discount * model_.agentReward(state, std::max(speed_before, state.speed), crash);
      if (crash) {
        break;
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
  alternatives_.clear();
  if (start.path.size() < 2) {
    reset();
    return std::nullopt;
  }
  const std::vector<Obstacle> agents = meetings(start, usualRoom());
  const double close = start.robot_progress + 0.5 * params_.lookahead;
  bool near = false;    // an agent is in the way soon,
  bool moving = false;  // and it is a moving one
  for (const Obstacle & agent : agents) {
    if (blocks(start, agent)) {
      status_.blocked = true;
      near = near || agent.s < close;
      moving = moving || (agent.s < close && std::isfinite(agent.until));
    }
  }
  if (!status_.blocked) {
    reset();
    return std::nullopt;
  }

  const auto hopeless = [&](double worth) {
      return worth < -kHopeless * std::abs(model_.crashPenalty(0.0));
    };
  status_.stay_value = value(start, trackOf(start, corridor, nullptr));
  status_.urgent = near && hopeless(status_.stay_value);

  struct Rated
  {
    Detour detour;
    double worth;
    double rating;
    bool tight;
  };
  const auto lessRated = [](const Rated & a, const Rated & b) {return a.rating < b.rating;};
  std::vector<Rated> rated;
  const auto rateAllSides = [&](const std::vector<Obstacle> & around, bool tight) {
      for (int side = 1; side < VelocityPomdp::kNumSteerings; ++side) {
        if (closed_sides & (1U << side)) {
          continue;
        }
        std::optional<Detour> detour = makeDetour(start, corridor, side, around);
        if (!detour) {
          continue;
        }
        const double worth = value(start, trackOf(start, corridor, &*detour));
        // Stay with the side of the previous cycles unless another is clearly better.
        const double rating = worth + (side == pending_side_ ? params_.value_margin : 0.0);
        rated.push_back(Rated{std::move(*detour), worth, rating, tight});
      }
    };
  rateAllSides(agents, false);
  auto best = std::max_element(rated.begin(), rated.end(), lessRated);
  if (status_.urgent) {
    // Rather pass closely than be run into. Waiting does not help against an agent that keeps
    // coming, and with every moment there is less room left to turn. With another way out, passing
    // closely is only for the case that it is refused.
    const bool no_other_way = best == rated.end() || hopeless(best->worth);
    const std::ptrdiff_t usual = best - rated.begin();
    rateAllSides(meetings(start, urgentRoom()), true);
    best = no_other_way ? std::max_element(rated.begin(), rated.end(), lessRated) :
      rated.begin() + usual;
  }
  if (best != rated.end()) {
    status_.best_side = best->detour.side;
    status_.best_value = best->worth;
    status_.tight = best->tight;
  }
  const auto worthIt = [&](const Rated & r) {
      return r.worth >= status_.stay_value + params_.value_margin;
    };
  if (best == rated.end() || !worthIt(*best)) {
    reset();
    return std::nullopt;
  }
  // Two sides can be equally good. Which of them is best this time does not matter.
  ++pending_cycles_;
  pending_side_ = status_.best_side;
  status_.cycles = pending_cycles_;
  if (pending_cycles_ < params_.commit_cycles && !moving && !status_.urgent) {
    return std::nullopt;
  }
  // The trajectory planner refuses a detour that comes closer than asked for, if only by a
  // centimetre. There is no time for another one.
  if (moving || status_.urgent) {
    for (Rated & r : rated) {
      if (!r.tight) {
        acceptCloser(r.detour);
      }
    }
  }
  std::iter_swap(rated.begin(), best);
  std::stable_sort(
    rated.begin() + 1, rated.end(),
    [&](const Rated & a, const Rated & b) {return lessRated(b, a);});
  for (auto it = rated.begin() + 1; it != rated.end(); ++it) {
    if (worthIt(*it)) {
      alternatives_.push_back(std::move(it->detour));
    }
  }
  return std::move(rated.front().detour);
}

}  // namespace amphix::behavior_planner
