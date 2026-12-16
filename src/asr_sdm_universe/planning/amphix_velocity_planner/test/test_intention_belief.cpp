#include <gtest/gtest.h>

#include <memory>
#include <numeric>
#include <vector>

#include "amphix_velocity_planner/intention_belief.hpp"

namespace avp = amphix::velocity_planner;
using avp::AgentObservation;
using avp::BeliefParams;
using avp::IntentionBelief;
using avp::IntentionTracker;
using avp::IntentionType;
using avp::ModelParams;
using avp::PlanningContext;
using avp::ReferencePath;
using avp::Vec3;
using avp::VelocityPomdp;
using avp::VelocityState;

namespace
{

/// Agent at the origin moving at 0.5 m/s, with two candidate paths: east (+x) and north (+y).
AgentObservation forkingAgent(const Vec3 & position, const Vec3 & velocity)
{
  AgentObservation a;
  a.id = 7;
  a.position = position;
  a.velocity = velocity;
  a.radius = 0.3;
  a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(0, 0, 0), Vec3(10, 0, 0)});
  a.predicted_paths.emplace_back(std::vector<Vec3>{Vec3(0, 0, 0), Vec3(0, 10, 0)});
  a.path_confidences = {0.5, 0.5};
  return a;
}

}  // namespace

TEST(IntentionTracker, Prior)
{
  ModelParams model;
  BeliefParams params;
  params.constant_velocity_prior = 0.1;
  params.stop_prior = 0.05;
  IntentionTracker tracker(model, params);

  AgentObservation a = forkingAgent(Vec3::Zero(), Vec3(0.5, 0, 0));
  a.path_confidences = {0.75, 0.25};
  const std::vector<double> prior = tracker.prior(a);
  ASSERT_EQ(prior.size(), 4u);
  EXPECT_NEAR(prior[0], 0.85 * 0.75, 1e-12);
  EXPECT_NEAR(prior[1], 0.85 * 0.25, 1e-12);
  EXPECT_NEAR(prior[2], 0.1, 1e-12);
  EXPECT_NEAR(prior[3], 0.05, 1e-12);

  const auto intentions = IntentionTracker::intentionsOf(a);
  ASSERT_EQ(intentions.size(), 4u);
  EXPECT_EQ(intentions[0].type, IntentionType::kPath);
  EXPECT_EQ(intentions[1].path_index, 1);
  EXPECT_EQ(intentions[2].type, IntentionType::kConstantVelocity);
  EXPECT_EQ(intentions[3].type, IntentionType::kStop);

  AgentObservation no_paths;
  const std::vector<double> plain = tracker.prior(no_paths);
  ASSERT_EQ(plain.size(), 2u);
  EXPECT_NEAR(plain[0], 0.95, 1e-12);
  EXPECT_NEAR(plain[1], 0.05, 1e-12);
}

TEST(IntentionTracker, LearnsWhichPathTheAgentFollows)
{
  ModelParams model;
  BeliefParams params;
  IntentionTracker tracker(model, params);

  // The agent walks east at 0.5 m/s; its velocity estimate is noisy and points north-east,
  // so the constant-velocity intention is not a perfect fit either.
  const double dt = 1.0 / 3.0;
  for (int k = 0; k < 6; ++k) {
    const Vec3 position(0.5 * dt * k, 0.0, 0.0);
    tracker.update({forkingAgent(position, Vec3(0.35, 0.35, 0.0))}, k * dt);
  }
  const std::vector<double> probs = tracker.probabilities(7);
  ASSERT_EQ(probs.size(), 4u);
  EXPECT_NEAR(std::accumulate(probs.begin(), probs.end(), 0.0), 1.0, 1e-9);
  EXPECT_GT(probs[0], 0.8);   // east
  EXPECT_LT(probs[1], 0.05);  // north
  // Smoothing keeps every intention possible.
  EXPECT_GT(probs[1], 0.0);
}

TEST(IntentionTracker, StandingAgentIsLikelyStopped)
{
  ModelParams model;
  BeliefParams params;
  IntentionTracker tracker(model, params);
  const double dt = 1.0 / 3.0;
  for (int k = 0; k < 5; ++k) {
    tracker.update({forkingAgent(Vec3::Zero(), Vec3(0.5, 0.0, 0.0))}, k * dt);
  }
  const std::vector<double> probs = tracker.probabilities(7);
  EXPECT_GT(probs[3], 0.5);
}

TEST(IntentionTracker, ResetsWhenPathsChangeAndForgetsAgents)
{
  ModelParams model;
  BeliefParams params;
  params.agent_timeout = 1.0;
  IntentionTracker tracker(model, params);
  const double dt = 1.0 / 3.0;
  for (int k = 0; k < 4; ++k) {
    tracker.update({forkingAgent(Vec3(0.5 * dt * k, 0, 0), Vec3(0.5, 0, 0))}, k * dt);
  }
  ASSERT_GT(tracker.probabilities(7)[0], 0.6);

  // Predictor now publishes a single path: back to the prior.
  AgentObservation single = forkingAgent(Vec3(0.7, 0, 0), Vec3(0.5, 0, 0));
  single.predicted_paths.pop_back();
  single.path_confidences = {1.0};
  tracker.update({single}, 4 * dt);
  EXPECT_EQ(tracker.probabilities(7), tracker.prior(single));

  // Not seen for longer than the timeout.
  tracker.update({}, 4 * dt + 0.5);
  EXPECT_EQ(tracker.size(), 1u);
  tracker.update({}, 4 * dt + 1.5);
  EXPECT_EQ(tracker.size(), 0u);
}

TEST(IntentionTracker, NearestAgents)
{
  ModelParams model;
  BeliefParams params;
  params.max_agents = 2;
  params.max_agent_distance = 10.0;
  IntentionTracker tracker(model, params);

  std::vector<AgentObservation> agents;
  for (int i = 0; i < 4; ++i) {
    AgentObservation a;
    a.id = 100 + i;
    a.position = Vec3(3.0 * (4 - i), 0, 0);  // 12, 9, 6, 3 m away
    agents.push_back(a);
  }
  tracker.update(agents, 0.0);
  const auto nearest = tracker.nearestAgents(Vec3::Zero());
  ASSERT_EQ(nearest.size(), 2u);
  EXPECT_EQ(nearest[0].observation.id, 103u);
  EXPECT_EQ(nearest[1].observation.id, 102u);
  EXPECT_EQ(nearest[0].intentions.size(), nearest[0].probabilities.size());
}

TEST(IntentionBelief, SamplesIntentionsFromProbabilities)
{
  ModelParams params;
  VelocityPomdp model(params);
  BeliefParams belief_params;
  IntentionTracker tracker(params, belief_params);
  tracker.update({forkingAgent(Vec3(2, 1, 0), Vec3(0.5, 0, 0))}, 0.0);

  auto ctx = std::make_shared<PlanningContext>();
  ctx->path = ReferencePath({Vec3(0, 0, 0), Vec3(10, 0, 0)});
  ctx->robot_progress = 1.0;
  ctx->robot_speed = 0.2;
  ctx->agents = tracker.nearestAgents(Vec3(1, 0, 0));
  ctx->agents[0].probabilities = {0.0, 1.0, 0.0, 0.0};
  model.setContext(ctx);

  IntentionBelief belief(&model, 3);
  std::vector<despot::State *> particles = belief.Sample(20);
  ASSERT_EQ(particles.size(), 20u);
  EXPECT_NEAR(despot::State::Weight(particles), 1.0, 1e-9);
  for (despot::State * p : particles) {
    const auto & s = static_cast<const VelocityState &>(*p);
    EXPECT_DOUBLE_EQ(s.progress, 1.0);
    EXPECT_DOUBLE_EQ(s.speed, 0.2);
    ASSERT_EQ(s.num_agents, 1);
    EXPECT_EQ(s.agents[0].intention, 1);
    // Start progress on the north path: projection of (2, 1) onto x = 0.
    EXPECT_NEAR(s.agents[0].progress, 1.0, 1e-9);
    model.Free(p);
  }
  EXPECT_EQ(model.NumActiveParticles(), 0);
}
