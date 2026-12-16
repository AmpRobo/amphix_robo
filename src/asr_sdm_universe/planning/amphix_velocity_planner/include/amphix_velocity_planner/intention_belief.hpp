#pragma once

/// Belief over the hidden intention of each agent, after Context-POMDP's crowd_belief.*:
///   IntentionTracker  ~ AgentBelief / CrowdBelief::Update: Bayes update across planning cycles
///   IntentionBelief   ~ CrowdBelief::Sample: particles for one search
///
/// An agent's intentions are its predicted paths (in the order the predictor publishes them),
/// then "keep the current velocity", then "stop". When the number of predicted paths of an agent
/// changes between cycles its belief restarts from the prior.

#include <despot/interface/belief.h>

#include <cstdint>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include "amphix_velocity_planner/types.hpp"
#include "amphix_velocity_planner/velocity_pomdp.hpp"

namespace amphix::velocity_planner
{

class IntentionTracker
{
public:
  IntentionTracker(const ModelParams & model, const BeliefParams & params);

  /// Bayes update with the agents observed at time `stamp` [s]. Call once per planning cycle,
  /// with all agents seen in that cycle. Agents unseen for BeliefParams::agent_timeout are dropped.
  void update(const std::vector<AgentObservation> & agents, double stamp);

  /// The agents nearest to `robot_position` (closest first, at most max_agents within
  /// max_agent_distance) with their intentions and current probabilities.
  std::vector<AgentContext> nearestAgents(const Vec3 & robot_position) const;

  /// Current probabilities of agent `id`; empty if it is not tracked.
  std::vector<double> probabilities(std::uint64_t id) const;
  std::size_t size() const { return tracks_.size(); }
  void clear() { tracks_.clear(); }

  /// One kPath intention per predicted path, then kConstantVelocity, then kStop.
  static std::vector<Intention> intentionsOf(const AgentObservation & agent);
  /// Predictor confidences scaled to share 1 - cv - stop; constant velocity and stop priors.
  std::vector<double> prior(const AgentObservation & agent) const;
  /// Position of `agent` after `dt` seconds under `intention` (no noise).
  static Vec3 predict(const AgentObservation & agent, const Intention & intention, double dt);
  /// Context-POMDP TransitionLikelihood: heading and travelled distance of the observed move
  /// compared with the predicted one.
  double transitionLikelihood(
    const Vec3 & past, const Vec3 & current, const Vec3 & predicted, double dt) const;

private:
  struct Track
  {
    AgentObservation last;
    std::vector<Intention> intentions;
    std::vector<double> probabilities;
    double stamp = 0.0;
  };

  ModelParams model_;
  BeliefParams params_;
  std::unordered_map<std::uint64_t, Track> tracks_;
};

/// Particles for one search: the robot and agents as in the model's PlanningContext, each agent's
/// intention drawn independently from its probabilities.
class IntentionBelief : public despot::Belief
{
public:
  IntentionBelief(const VelocityPomdp * model, unsigned int seed);

  std::vector<despot::State *> Sample(int num) const override;
  void Update(despot::ACT_TYPE, despot::OBS_TYPE) override {}
  despot::Belief * MakeCopy() const override;
  std::string text() const override;

private:
  const VelocityPomdp * velocity_model_;
  mutable std::mt19937 rng_;
};

}  // namespace amphix::velocity_planner
