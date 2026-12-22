#pragma once

/// Decides whether to go around agents standing on the reference path, and on which side.
///
/// The POMDP search picks a heading rate for the next step only, and with a cost on leaving the
/// path it turns at the last moment that still works. Replanning a trajectory takes longer than
/// that. So the choice is made here ahead of time, over whole manoeuvres: stay on the path, or
/// pass on one of the eight steering sides. Each is a path of its own and is rated like the
/// search rates its actions, by simulating the POMDP model over the intention belief with the
/// same rewards. The speed along whichever path is executed remains the POMDP's.
///
/// No ROS dependency.

#include <cstdint>
#include <optional>
#include <vector>

#include "amphix_behavior_planner/types.hpp"
#include "amphix_behavior_planner/velocity_pomdp.hpp"

namespace amphix::behavior_planner
{

struct DetourParams
{
  double lookahead = 5.0;         ///< [m] go around agents up to this far ahead on the path
  /// [m/s] only around agents slower than this. For a moving agent the gap has moved on by the
  /// time the robot gets there; the speed decides about those.
  double max_agent_speed = 0.15;
  double clearance = 0.1;         ///< [m] kept beyond the collision distance
  double min_turn_radius = 0.5;   ///< [m] tightest turn a detour may count on (at low speed)
  double value_margin = 0.3;      ///< a detour has to be worth this much more than staying
  int commit_cycles = 3;          ///< request a side once it was best this many cycles in a row
  double horizon = 20.0;          ///< [s] simulated per manoeuvre
  int num_scenarios = 20;         ///< simulations per manoeuvre
};

/// How far the reference path can be moved to each side, by arc length.
struct Corridor
{
  struct Bounds
  {
    double left = 0.0;
    double right = 0.0;
    double up = 0.0;
    double down = 0.0;
  };
  double start = 0.0;
  double spacing = 0.0;
  std::vector<Bounds> bounds;

  /// The tighter of the two samples around s. The first and last sample extend beyond the ends.
  Bounds at(double s) const;
  /// Whether an offset fits at s.
  bool fits(double s, double lateral, double vertical) const;
};

struct Detour
{
  int side = VelocityPomdp::kCenter;   ///< VelocityPomdp::Steering
  double offset = 0.0;                 ///< [m] largest distance from the reference path
  std::vector<Vec3> guide;             ///< from the robot to where it is back on the path
  /// Centers of the standing agents ahead: those gone around, and those the path already passes,
  /// which reshaping it must not bring back into the way.
  std::vector<Vec3> keep_out;
  std::vector<double> keep_out_radius; ///< [m] collision distance of each
};

class DetourPlanner
{
public:
  /// What the last plan() found, for logging.
  struct Status
  {
    bool blocked = false;                ///< agents to go around on the path
    int best_side = VelocityPomdp::kCenter;  ///< best detour, kCenter if none is possible
    double best_value = 0.0;
    double stay_value = 0.0;
    int cycles = 0;                      ///< in a row that best_side was worth it
  };

  /// `discount` per step, as in the search.
  DetourPlanner(
    const ModelParams & model, const DetourParams & params, double discount, unsigned int seed);

  /// One cycle from the start state of the search (BehaviorPlanner::startContext()). Sides with
  /// bit `side` set in `closed_sides` are left out. Returns the detour to ask for, if any.
  std::optional<Detour> plan(
    const PlanningContext & start, const Corridor & corridor, std::uint32_t closed_sides);

  /// Forget the side of the previous cycles.
  void reset();
  const Status & status() const { return status_; }

  /// The detour to `side` around whatever stands on the path; nothing when there is nothing to go
  /// around, no room or no distance left for it.
  std::optional<Detour> makeDetour(
    const PlanningContext & start, const Corridor & corridor, int side) const;

private:
  /// Agent standing on, or close beside, the path.
  struct Obstacle
  {
    double s;         ///< [m] arc length of the closest path point
    double lateral;   ///< [m] offset from there
    double vertical;
    double radius;    ///< [m] collision distance
    Vec3 position;
  };
  struct Track;

  /// makeDetour() with ramps out and back of these lengths, relative to the tightest turns at
  /// full speed.
  std::optional<Detour> shapeDetour(
    const PlanningContext & start, const Corridor & corridor, int side,
    const std::vector<Obstacle> & agents, double slack_out, double slack_back) const;
  std::vector<Obstacle> slowAgents(const PlanningContext & start) const;
  /// Whether the agent has to be gone around now: on the path, within the lookahead.
  bool blocks(const PlanningContext & start, const Obstacle & agent) const;
  /// Discounted reward of driving along the track, averaged over the scenarios.
  double value(const PlanningContext & start, const Track & track);
  Track trackOf(const PlanningContext & start, const Detour * detour) const;

  ModelParams model_params_;
  DetourParams params_;
  double discount_;
  unsigned int seed_;
  VelocityPomdp model_;   ///< speed only: a track is its own reference path
  unsigned int cycle_ = 0;
  int pending_side_ = VelocityPomdp::kCenter;
  int pending_cycles_ = 0;
  Status status_;
};

}  // namespace amphix::behavior_planner
