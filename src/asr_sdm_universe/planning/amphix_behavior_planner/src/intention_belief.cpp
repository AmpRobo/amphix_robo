#include "amphix_behavior_planner/intention_belief.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>

namespace amphix::behavior_planner
{

namespace
{

/// Floor added to each likelihood factor so that no intention is ruled out by one bad sample
/// (Context-POMDP: K = 0.001).
constexpr double kLikelihoodFloor = 0.001;

double gaussianDensity(double x, double stddev)
{
  return std::exp(-0.5 * x * x / (stddev * stddev)) / (stddev * std::sqrt(2.0 * M_PI));
}

void normalize(std::vector<double> & probs)
{
  const double total = std::accumulate(probs.begin(), probs.end(), 0.0);
  if (total <= 0.0 || !std::isfinite(total)) {
    std::fill(probs.begin(), probs.end(), probs.empty() ? 0.0 : 1.0 / probs.size());
    return;
  }
  for (double & p : probs) {
    p /= total;
  }
}

}  // namespace

// ------------------------------------------------------------------------------------------------
// IntentionTracker

IntentionTracker::IntentionTracker(const ModelParams & model, const BeliefParams & params)
: model_(model), params_(params)
{
}

std::vector<Intention> IntentionTracker::intentionsOf(const AgentObservation & agent)
{
  std::vector<Intention> intentions;
  intentions.reserve(agent.predicted_paths.size() + 2);
  for (std::size_t k = 0; k < agent.predicted_paths.size(); ++k) {
    Intention intention;
    intention.type = IntentionType::kPath;
    intention.path_index = static_cast<int>(k);
    intention.start_progress = agent.predicted_paths[k].project(agent.position).s;
    intentions.push_back(intention);
  }
  Intention constant_velocity;
  constant_velocity.type = IntentionType::kConstantVelocity;
  intentions.push_back(constant_velocity);
  Intention stop;
  stop.type = IntentionType::kStop;
  intentions.push_back(stop);
  return intentions;
}

std::vector<double> IntentionTracker::prior(const AgentObservation & agent) const
{
  const std::size_t num_paths = agent.predicted_paths.size();
  std::vector<double> probs(num_paths + 2, 0.0);
  const double stop = std::clamp(params_.stop_prior, 0.0, 1.0);
  if (num_paths == 0) {
    probs[0] = 1.0 - stop;
    probs[1] = stop;
    normalize(probs);
    return probs;
  }

  const double cv = std::clamp(params_.constant_velocity_prior, 0.0, 1.0 - stop);
  const double path_share = 1.0 - cv - stop;
  double confidence_sum = 0.0;
  for (std::size_t k = 0; k < num_paths; ++k) {
    if (k < agent.path_confidences.size()) {
      confidence_sum += std::max(agent.path_confidences[k], 0.0);
    }
  }
  for (std::size_t k = 0; k < num_paths; ++k) {
    const double confidence =
      k < agent.path_confidences.size() ? std::max(agent.path_confidences[k], 0.0) : 0.0;
    probs[k] = path_share *
      (confidence_sum > 0.0 ? confidence / confidence_sum : 1.0 / num_paths);
  }
  probs[num_paths] = cv;
  probs[num_paths + 1] = stop;
  normalize(probs);
  return probs;
}

Vec3 IntentionTracker::predict(const AgentObservation & agent, const Intention & intention, double dt)
{
  const double speed = agent.velocity.norm();
  switch (intention.type) {
    case IntentionType::kPath: {
        const ReferencePath & path = agent.predicted_paths[intention.path_index];
        return path.positionAt(path.project(agent.position).s + speed * dt);
      }
    case IntentionType::kConstantVelocity:
      return agent.position + agent.velocity * dt;
    case IntentionType::kStop:
    default:
      return agent.position;
  }
}

double IntentionTracker::transitionLikelihood(
  const Vec3 & past, const Vec3 & current, const Vec3 & predicted, double dt) const
{
  const double distance_stddev = std::max(model_.agent_speed_noise * dt, 0.01);
  const Vec3 moved = current - past;
  const Vec3 expected = predicted - past;
  const double moved_len = moved.norm();
  const double expected_len = expected.norm();

  // The heading only means something when both moves are longer than the distance noise.
  double angle_error = 0.0;
  const double min_len = 0.5 * distance_stddev;
  if (moved_len > min_len && expected_len > min_len) {
    angle_error = std::acos(std::clamp(moved.dot(expected) / (moved_len * expected_len), -1.0, 1.0));
  }
  const double angle_prob =
    gaussianDensity(angle_error, model_.agent_heading_noise) + kLikelihoodFloor;
  const double distance_prob =
    gaussianDensity(moved_len - expected_len, distance_stddev) + kLikelihoodFloor;
  return angle_prob * distance_prob;
}

void IntentionTracker::update(const std::vector<AgentObservation> & agents, double stamp)
{
  for (const AgentObservation & agent : agents) {
    std::vector<Intention> intentions = intentionsOf(agent);
    std::vector<double> prior_probs = prior(agent);

    auto it = tracks_.find(agent.id);
    if (it == tracks_.end()) {
      tracks_.emplace(agent.id, Track{agent, std::move(intentions), std::move(prior_probs), stamp});
      continue;
    }

    Track & track = it->second;
    const double dt = stamp - track.stamp;
    if (track.intentions.size() != intentions.size()) {
      track.probabilities = prior_probs;  // the predictor changed the set of paths
    } else if (dt > 1e-6) {
      std::vector<double> posterior(intentions.size());
      for (std::size_t k = 0; k < intentions.size(); ++k) {
        const Vec3 predicted = predict(track.last, track.intentions[k], dt);
        posterior[k] = track.probabilities[k] *
          transitionLikelihood(track.last.position, agent.position, predicted, dt);
      }
      normalize(posterior);
      const double w = std::clamp(params_.smoothing, 0.0, 1.0);
      for (std::size_t k = 0; k < posterior.size(); ++k) {
        posterior[k] = (1.0 - w) * posterior[k] + w * prior_probs[k];
      }
      normalize(posterior);
      track.probabilities = std::move(posterior);
    }
    if (dt > 1e-6 || track.intentions.size() != intentions.size()) {
      track.last = agent;
      track.intentions = std::move(intentions);
      track.stamp = stamp;
    }
  }

  for (auto it = tracks_.begin(); it != tracks_.end(); ) {
    if (stamp - it->second.stamp > params_.agent_timeout) {
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }
}

std::vector<AgentContext> IntentionTracker::nearestAgents(const Vec3 & robot_position) const
{
  std::vector<std::pair<double, const Track *>> candidates;
  candidates.reserve(tracks_.size());
  for (const auto & [id, track] : tracks_) {
    (void)id;
    const double distance = (track.last.position - robot_position).norm();
    if (distance <= params_.max_agent_distance) {
      candidates.emplace_back(distance, &track);
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
      return a.first < b.first || (a.first == b.first && a.second->last.id < b.second->last.id);
    });

  const std::size_t limit = static_cast<std::size_t>(
    std::clamp(params_.max_agents, 0, kMaxAgents));
  std::vector<AgentContext> agents;
  for (std::size_t i = 0; i < candidates.size() && i < limit; ++i) {
    const Track & track = *candidates[i].second;
    AgentContext agent;
    agent.observation = track.last;
    agent.intentions = track.intentions;
    agent.probabilities = track.probabilities;
    agents.push_back(std::move(agent));
  }
  return agents;
}

std::vector<double> IntentionTracker::probabilities(std::uint64_t id) const
{
  const auto it = tracks_.find(id);
  return it == tracks_.end() ? std::vector<double>{} : it->second.probabilities;
}

// ------------------------------------------------------------------------------------------------
// IntentionBelief

IntentionBelief::IntentionBelief(const VelocityPomdp * model, unsigned int seed)
: despot::Belief(model), velocity_model_(model), rng_(seed)
{
}

std::vector<despot::State *> IntentionBelief::Sample(int num) const
{
  const PlanningContext & ctx = velocity_model_->context();
  std::vector<std::discrete_distribution<int>> distributions;
  distributions.reserve(ctx.agents.size());
  for (const AgentContext & agent : ctx.agents) {
    distributions.emplace_back(agent.probabilities.begin(), agent.probabilities.end());
  }

  std::vector<despot::State *> particles;
  particles.reserve(num);
  std::vector<int> intentions(ctx.agents.size(), 0);
  for (int i = 0; i < num; ++i) {
    for (std::size_t j = 0; j < distributions.size(); ++j) {
      intentions[j] = distributions[j](rng_);
    }
    auto * state = static_cast<VelocityState *>(velocity_model_->Allocate(i, 1.0 / num));
    velocity_model_->initState(*state, intentions);
    particles.push_back(state);
  }
  return particles;
}

despot::Belief * IntentionBelief::MakeCopy() const
{
  return new IntentionBelief(*this);
}

std::string IntentionBelief::text() const
{
  const PlanningContext & ctx = velocity_model_->context();
  std::ostringstream out;
  out << "IntentionBelief: robot s=" << ctx.robot_progress << " v=" << ctx.robot_speed;
  for (const AgentContext & agent : ctx.agents) {
    out << " | agent " << agent.observation.id << ":";
    for (double p : agent.probabilities) {
      out << " " << p;
    }
  }
  return out.str();
}

}  // namespace amphix::behavior_planner
