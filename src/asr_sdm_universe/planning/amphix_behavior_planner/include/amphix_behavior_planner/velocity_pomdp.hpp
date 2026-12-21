#pragma once

/// POMDP for longitudinal speed control along a fixed reference path, after the Context-POMDP
/// model (https://github.com/AdaCompNUS/context-pomdp, car_hyp_despot/src/planner/context_pomdp.*)
/// with the steering half removed.
///
/// State:  robot arc length and speed on the path; for each nearby agent its position,
///         velocity and hidden intention (one of its predicted paths, constant velocity, stop).
/// Action: KEEP / ACCELERATE / DECELERATE (Context-POMDP ACT_CUR / ACT_ACC / ACT_DEC).
/// Reward: crash penalty (terminal), speed term pulling toward the reference speed,
///         small penalty on decelerating.
/// Observation: discretized robot progress / speed and agent positions.
///
/// The model is CPU only. Step() may run on several search threads at once: it only reads
/// the shared PlanningContext and draws its noise from the scenario random number.

#include <despot/interface/default_policy.h>
#include <despot/interface/lower_bound.h>
#include <despot/interface/pomdp.h>
#include <despot/interface/upper_bound.h>
#include <despot/util/memorypool.h>

#include <string>
#include <vector>

#include "amphix_behavior_planner/types.hpp"

namespace amphix::velocity_planner
{

struct AgentState
{
  Vec3 position;
  Vec3 velocity;
  double speed;          ///< [m/s] observed speed, used to move along a path intention
  double progress;       ///< [m] arc length on the intention path
  double radius;
  int context_index;     ///< into PlanningContext::agents
  int intention;         ///< into AgentContext::intentions
};

class VelocityState : public despot::State
{
public:
  double progress = 0.0;  ///< [m] robot arc length on the reference path
  double speed = 0.0;     ///< [m/s] robot speed
  int num_agents = 0;
  AgentState agents[kMaxAgents];

  std::string text() const override;
};

class VelocityPomdp : public despot::DSPOMDP
{
public:
  enum Action : int { kKeep = 0, kAccelerate = 1, kDecelerate = 2 };
  static constexpr int kNumActions = 3;
  static const char * actionName(int action);

  explicit VelocityPomdp(const ModelParams & params);

  /// Context for the next search. Must not be called while a search is running.
  void setContext(PlanningContextConstPtr context);
  const PlanningContext & context() const { return *context_; }
  const ModelParams & params() const { return params_; }

  /// Fill `state` with the context's start state, agent i taking intention intentions[i].
  void initState(VelocityState & state, const std::vector<int> & intentions) const;

  // --- Model pieces, public for the bounds, the planner and the tests -------------------------
  double acceleration(int action) const;
  /// Speed the reward pulls toward: max_speed, or the braking curve into the path end.
  double referenceSpeed(double progress) const;
  void stepRobot(VelocityState & state, int action) const;
  /// `speed_noise` and `heading_noise` are standard normal draws.
  void stepAgent(AgentState & agent, double speed_noise, double heading_noise) const;
  /// Distance between the robot body and agent i, minus radii and margin (< 0: collision).
  double clearance(const VelocityState & state, int agent_index) const;
  bool inCollision(const VelocityState & state, int * agent_index = nullptr) const;
  bool reachedGoal(const VelocityState & state) const;
  bool overshotPathEnd(const VelocityState & state) const;
  double speedReward(const VelocityState & state) const;
  double actionPenalty(int action) const;
  double crashPenalty(double speed) const;
  /// Rule-based policy used for rollouts (Context-POMDP WorldModel::DefaultStatePolicy).
  int rolloutAction(const VelocityState & state) const;
  despot::OBS_TYPE observe(const VelocityState & state) const;

  // --- DSPOMDP --------------------------------------------------------------------------------
  bool Step(
    despot::State & state, double random_num, despot::ACT_TYPE action, double & reward,
    despot::OBS_TYPE & obs) const override;
  int NumActions() const override { return kNumActions; }
  int NumObservations() const override;
  double ObsProb(
    despot::OBS_TYPE obs, const despot::State & state, despot::ACT_TYPE action) const override;
  despot::Belief * InitialBelief(const despot::State * start, std::string type) const override;
  double GetMaxReward() const override { return 0.0; }
  despot::ValuedAction GetBestAction() const override;

  despot::ParticleUpperBound * CreateParticleUpperBound(std::string name) const override;
  despot::ScenarioUpperBound * CreateScenarioUpperBound(
    std::string name, std::string particle_bound_name) const override;
  despot::ParticleLowerBound * CreateParticleLowerBound(std::string name) const override;
  /// Rollouts with rolloutAction(). The returned policy does not own its particle lower bound:
  /// pass one from CreateParticleLowerBound() and delete both.
  despot::ScenarioLowerBound * CreateScenarioLowerBound(
    std::string name, std::string particle_bound_name) const override;
  despot::ScenarioLowerBound * CreateRolloutPolicy(despot::ParticleLowerBound * leaf_bound) const;

  void PrintState(const despot::State & state, std::ostream & out) const override;
  void PrintObs(const despot::State & state, despot::OBS_TYPE obs, std::ostream & out)
  const override;
  void PrintAction(despot::ACT_TYPE action, std::ostream & out) const override;
  void PrintBelief(const despot::Belief & belief, std::ostream & out) const override;

  despot::State * Allocate(int state_id, double weight) const override;
  despot::State * Copy(const despot::State * particle) const override;
  void Free(despot::State * particle) const override;
  int NumActiveParticles() const override;

  // --- GPU hooks: this model has no GPU implementation -----------------------------------------
  despot::Dvc_State * AllocGPUParticles(int, despot::MEMORY_MODE, despot::Dvc_State ***) const
  override
  {
    return nullptr;
  }
  void DeleteGPUParticles(despot::MEMORY_MODE, despot::Dvc_State **) const override {}
  void CopyGPUParticlesFromParent(
    despot::Dvc_State *, despot::Dvc_State *, int, int *, int, bool, despot::Dvc_RandomStreams *,
    int, void *, int) const override
  {
  }
  despot::Dvc_State * CopyParticlesToGPU(
    despot::Dvc_State *, const std::vector<despot::State *> &, bool) const override
  {
    return nullptr;
  }
  void CopyParticleIDsToGPU(int *, const std::vector<int> &, void *) const override {}
  void InitGPUModel() override {}
  void InitGPUUpperBound(std::string, std::string) const override {}
  void InitGPULowerBound(std::string, std::string) const override {}
  void DeleteGPUModel() override {}
  void DeleteGPUUpperBound(std::string, std::string) override {}
  void DeleteGPULowerBound(std::string, std::string) override {}
  void CreateMemoryPool() const override {}
  void DestroyMemoryPool(despot::MEMORY_MODE) const override {}
  int ParallelismInStep() const override { return 1; }

private:
  /// Robot body as a polyline rear -> reference point -> front.
  void robotBody(double progress, Vec3 (&body)[3]) const;

  ModelParams params_;
  PlanningContextConstPtr context_;
  mutable despot::MemoryPool<VelocityState> memory_pool_;
};

}  // namespace amphix::velocity_planner
