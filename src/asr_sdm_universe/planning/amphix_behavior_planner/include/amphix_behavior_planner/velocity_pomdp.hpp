#pragma once

/// POMDP for speed and steering along a reference path, after the Context-POMDP model
/// (https://github.com/AdaCompNUS/context-pomdp, car_hyp_despot/src/planner/context_pomdp.*),
/// with the car's steering angles replaced by 3D heading rates relative to the path.
///
/// State:  robot arc length, speed, lateral / vertical offset and yaw / pitch heading offset in
///         the path frame; for each nearby agent its position, velocity and hidden intention
///         (one of its predicted paths, constant velocity, stop).
/// Action: speed (KEEP / ACCELERATE / DECELERATE, Context-POMDP ACT_CUR / ACT_ACC / ACT_DEC)
///         times steering (CENTER and the eight directions UP_LEFT ... DOWN_RIGHT):
///         27 actions, or the 3 speed actions alone when steering is disabled.
///         Action index = steering * 3 + speed, so 0..2 are the speed actions going straight.
/// Reward: crash penalty (terminal), speed term pulling toward the reference speed,
///         small penalty on decelerating, offset from the path, and turning.
/// Observation: discretized robot progress / speed / offsets / heading and agent positions.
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

namespace amphix::behavior_planner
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
  // Pose in the path frame (ReferencePath::frameAt(progress)); all zero without steering.
  double lateral_offset = 0.0;   ///< [m] toward frame.left
  double vertical_offset = 0.0;  ///< [m] toward frame.up
  double yaw_offset = 0.0;       ///< [rad] heading toward frame.left
  double pitch_offset = 0.0;     ///< [rad] heading toward frame.up
  int num_agents = 0;
  AgentState agents[kMaxAgents];

  std::string text() const override;
};

class VelocityPomdp : public despot::DSPOMDP
{
public:
  /// Speed part of an action. These are also the full actions that go straight.
  enum Action : int { kKeep = 0, kAccelerate = 1, kDecelerate = 2 };
  static constexpr int kNumSpeedActions = 3;
  /// Steering part of an action: yaw rate left / 0 / right times pitch rate up / 0 / down.
  /// Same values as the STEERING_* constants of asr_sdm_planning_msgs/msg/VelocityCommand.
  enum Steering : int
  {
    kCenter = 0,
    kUpLeft = 1,
    kUp = 2,
    kUpRight = 3,
    kLeft = 4,
    kRight = 5,
    kDownLeft = 6,
    kDown = 7,
    kDownRight = 8,
  };
  static constexpr int kNumSteerings = 9;

  static int speedOf(despot::ACT_TYPE action) { return action % kNumSpeedActions; }
  static int steeringOf(despot::ACT_TYPE action) { return action / kNumSpeedActions; }
  static despot::ACT_TYPE encodeAction(int speed, int steering)
  {
    return steering * kNumSpeedActions + speed;
  }
  /// +1 left, 0, -1 right.
  static int yawDirection(int steering);
  /// +1 up, 0, -1 down.
  static int pitchDirection(int steering);
  /// Steering with these directions (each -1, 0 or +1).
  static int steeringFor(int yaw_direction, int pitch_direction);

  /// Name of the speed part (KEEP / ACCELERATE / DECELERATE).
  static const char * actionName(int action);
  static const char * steeringName(int steering);

  explicit VelocityPomdp(const ModelParams & params);

  /// Context for the next search. Must not be called while a search is running.
  void setContext(PlanningContextConstPtr context);
  const PlanningContext & context() const { return *context_; }
  const ModelParams & params() const { return params_; }

  /// Fill `state` with the context's start state, agent i taking intention intentions[i].
  void initState(VelocityState & state, const std::vector<int> & intentions) const;

  // --- Model pieces, public for the bounds, the planner and the tests -------------------------
  bool steeringEnabled() const { return params_.steering.enabled; }
  /// Signed acceleration of the speed part of `action`.
  double acceleration(int action) const;
  /// [rad/s] largest yaw / pitch rate at `speed`: the rate limit, or max_curvature * speed.
  double maxYawRate(double speed) const;
  double maxPitchRate(double speed) const;
  /// Speed the reward pulls toward: max_speed, or the braking curve into the path end.
  double referenceSpeed(double progress) const;
  /// One step of speed and steering. The robot moves along its heading (yaw / pitch offset
  /// relative to the path), turning at most maxYawRate / maxPitchRate; the offsets stay inside
  /// the corridor, and a heading that points out of it is turned back to the path direction.
  void stepRobot(VelocityState & state, int action) const;
  /// `duration` seconds of carrying out a command already given: ramp to `target_speed` with
  /// the acceleration limits and hold it, turning as `steering` says.
  void continueCommand(
    VelocityState & state, double target_speed, int steering, double duration) const;
  /// Robot reference point and unit heading in the planning frame.
  Vec3 robotPosition(const VelocityState & state) const;
  Vec3 robotHeading(const VelocityState & state) const;
  /// `speed_noise` and `heading_noise` are standard normal draws.
  void stepAgent(AgentState & agent, double speed_noise, double heading_noise) const;
  /// Distance between the robot body and agent i, minus radii and margin (< 0: collision).
  double clearance(const VelocityState & state, int agent_index) const;
  bool inCollision(const VelocityState & state, int * agent_index = nullptr) const;
  bool reachedGoal(const VelocityState & state) const;
  bool overshotPathEnd(const VelocityState & state) const;
  double speedReward(const VelocityState & state) const;
  /// Cost of being off the path (<= 0).
  double offsetReward(const VelocityState & state) const;
  double actionPenalty(int action) const;
  double crashPenalty(double speed) const;
  /// Rule-based policy used for rollouts (Context-POMDP WorldModel::DefaultStatePolicy):
  /// brakes for agents in the corridor, swerves away from them when steering is enabled,
  /// and otherwise heads back to the path.
  int rolloutAction(const VelocityState & state) const;
  despot::OBS_TYPE observe(const VelocityState & state) const;

  // --- DSPOMDP --------------------------------------------------------------------------------
  bool Step(
    despot::State & state, double random_num, despot::ACT_TYPE action, double & reward,
    despot::OBS_TYPE & obs) const override;
  int NumActions() const override
  {
    return steeringEnabled() ? kNumSpeedActions * kNumSteerings : kNumSpeedActions;
  }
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
  /// Move `distance` along the heading within `dt`, turning as `steering` says.
  void moveRobot(VelocityState & state, double distance, int steering, double dt) const;
  /// Move an agent under its intention for `dt`, its heading off by `heading_error` [rad]
  /// (constant velocity only).
  void moveAgent(AgentState & agent, double speed, double heading_error, double dt) const;
  /// Robot body as a polyline rear -> reference point -> front. Along the heading, in the path
  /// frame, so a robot on the path with zero heading offset bends with the path.
  void robotBody(const VelocityState & state, Vec3 (&body)[3]) const;
  /// Steering direction (-1, 0, +1) that turns `offset` toward `target` this step.
  int turnToward(double offset, double target, double rate) const;

  ModelParams params_;
  PlanningContextConstPtr context_;
  mutable despot::MemoryPool<VelocityState> memory_pool_;
};

}  // namespace amphix::behavior_planner
