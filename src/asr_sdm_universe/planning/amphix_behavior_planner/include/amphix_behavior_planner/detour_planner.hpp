#pragma once

/// Decides whether to go around agents on the reference path, and on which side.
///
/// A moving agent is gone around where the robot meets it, not where it is now: the places it
/// takes, under each of its likely intentions, while any of the body would be there.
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
  double lookahead = 5.0;         ///< [m] go around agents met up to this far ahead on the path
  double max_agent_speed = 1.0;   ///< [m/s] faster ones are left to the speed
  /// Intentions less likely than this are not gone around, except for the most likely one.
  double min_probability = 0.1;
  /// [s] the robot may be this much earlier or later than when driving on at full speed.
  double timing_margin = 1.0;
  double clearance = 0.1;         ///< [m] kept beyond the collision distance
  double min_turn_radius = 0.5;   ///< [m] tightest turn a detour may count on (at low speed)
  double value_margin = 0.3;      ///< a detour has to be worth this much more than staying
  /// Request a detour once one was worth it this many cycles in a row. At once around a moving
  /// agent met closer than half the lookahead: the way around it is only open for a moment.
  int commit_cycles = 3;
  /// Urgent: there, the robot is likely to be run into if it stays on the path. Where no detour
  /// keeps the collision margin of the model, one that only keeps this much will do. [m]
  double urgent_margin = 0.05;
  double urgent_timing_margin = 0.25;  ///< [s] timing_margin of such a detour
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
  /// From the reference path to the nominal one, the path without detours around agents.
  struct Offset
  {
    double left = 0.0;
    double up = 0.0;
  };
  double start = 0.0;
  double spacing = 0.0;
  std::vector<Bounds> bounds;
  std::vector<Offset> nominal;  ///< at the same samples; empty: the path is the nominal one

  /// The tighter of the two samples around s. The first and last sample extend beyond the ends.
  Bounds at(double s) const;
  /// Whether an offset fits at s.
  bool fits(double s, double lateral, double vertical) const;
  /// Interpolated between the samples.
  Offset nominalAt(double s) const;
  /// Arc length of the last sample.
  double end() const;
  /// No further than this from the nominal path. On a detour there is less room further out, and
  /// more on the way back.
  void limitTo(double lateral, double vertical);
};

struct Detour
{
  int side = VelocityPomdp::kCenter;   ///< VelocityPomdp::Steering
  double offset = 0.0;                 ///< [m] largest distance from the nominal path
  std::vector<Vec3> guide;             ///< from the robot to where it is back on the path
  /// Where the agents ahead are when the robot passes: those gone around, and those the path
  /// already passes, which reshaping it must not bring back into the way. A moving agent takes
  /// several of these, one after the other.
  std::vector<Vec3> keep_out;
  std::vector<double> keep_out_radius; ///< [m] never closer to each
  double keep_out_margin = 0.0;        ///< [m] rather this much further away
  /// [s] from the start state until the agent has left it for good; infinite where it stays.
  std::vector<double> keep_out_until;
};

class DetourPlanner
{
public:
  /// What the last plan() found, for logging.
  struct Status
  {
    bool blocked = false;                ///< agents to go around are met on the path
    int best_side = VelocityPomdp::kCenter;  ///< best detour, kCenter if none is possible
    double best_value = 0.0;
    double stay_value = 0.0;
    int cycles = 0;                      ///< in a row that a detour was worth it
    bool urgent = false;                 ///< likely to be run into soon on the path
    bool tight = false;                  ///< the best detour only keeps urgent_margin
  };

  /// `discount` per step, as in the search.
  DetourPlanner(
    const ModelParams & model, const DetourParams & params, double discount, unsigned int seed);

  /// One cycle from the start state of the search (BehaviorPlanner::startContext()). Sides with
  /// bit `side` set in `closed_sides` are left out. Returns the detour to ask for, if any; see also
  /// alternatives().
  std::optional<Detour> plan(
    const PlanningContext & start, const Corridor & corridor, std::uint32_t closed_sides);

  /// What to ask for if the detour of the last plan() is refused, best first: the other sides that
  /// are worth more than staying and, when it is urgent, also those that pass closely. A side can
  /// come up twice, with and without the usual distance.
  const std::vector<Detour> & alternatives() const { return alternatives_; }

  /// Forget the side of the previous cycles.
  void reset();
  const Status & status() const { return status_; }

  /// The detour to `side` around whatever stands on the path; nothing when there is nothing to go
  /// around, no room or no distance left for it.
  std::optional<Detour> makeDetour(
    const PlanningContext & start, const Corridor & corridor, int side) const;

private:
  /// What an agent takes of the cross-section of the path at one moment: where the body is closest
  /// to it then. Beside the body that is the agent itself; in front of the nose or behind the tail
  /// it takes less, the further away it is. The path where the body is not is left out: an oncoming
  /// agent walks where the tail has just been.
  struct Obstacle
  {
    double s;         ///< [m] arc length of the cross-section
    double lateral;   ///< [m] offset of the agent from the path
    double vertical;
    double radius;    ///< [m] kept free around it there; the collision distance beside the body
    double clearance; ///< [m] a detour keeps beyond that
    Vec3 position;    ///< center, in the cross-section
    double until;     ///< [s] from the start state, when the agent has left; infinite if it stays
    int meeting;      ///< the same for all moments of one agent under one intention
    /// The robot is still beside this agent where the prediction ends: there is no telling where
    /// a detour could come back.
    bool open_ended;
  };
  struct Track;

  /// makeDetour() with ramps out and back of these lengths, relative to the tightest turns at
  /// full speed.
  std::optional<Detour> shapeDetour(
    const PlanningContext & start, const Corridor & corridor, int side,
    const std::vector<Obstacle> & agents, double slack_out, double slack_back) const;
  std::optional<Detour> makeDetour(
    const PlanningContext & start, const Corridor & corridor, int side,
    const std::vector<Obstacle> & agents) const;
  /// What a detour has to keep to an agent.
  struct Room
  {
    double margin;      ///< [m] between the radii
    double clearance;   ///< [m] rather this much more
    double timing;      ///< [s] with the robot this much early or late
  };
  Room usualRoom() const;
  Room urgentRoom() const;
  /// Where the agents are met when the robot drives on along the path, up to two lookaheads ahead,
  /// each from the first moment to the last. Agents that are gone by then, or get there after the
  /// tail has left, are not met.
  std::vector<Obstacle> meetings(const PlanningContext & start, const Room & room) const;
  /// Whether the agent has to be gone around now: on the path, within the lookahead.
  bool blocks(const PlanningContext & start, const Obstacle & agent) const;
  /// Discounted reward of driving along the track, averaged over the scenarios: the better of
  /// passing the agents in time and yielding to them, as in the rollouts of the search.
  double value(const PlanningContext & start, const Track & track);
  double value(const Track & track, bool yield) const;
  /// The body when the robot of `start` takes another path from here on, where it is at `progress`.
  /// Null when its joint angles are not known.
  PredictedBodyConstPtr bodyAlong(
    const PlanningContext & start, const ReferencePath & path, double progress) const;
  /// Never closer only down to urgent_margin, and rather as far away as before.
  void acceptCloser(Detour & detour) const;
  Track trackOf(
    const PlanningContext & start, const Corridor & corridor, const Detour * detour) const;

  ModelParams model_params_;
  DetourParams params_;
  double discount_;
  unsigned int seed_;
  VelocityPomdp model_;   ///< speed only: a track is its own reference path
  body_model::BodyModel body_model_;
  unsigned int cycle_ = 0;
  int pending_side_ = VelocityPomdp::kCenter;
  int pending_cycles_ = 0;
  Status status_;
  std::vector<Detour> alternatives_;
};

}  // namespace amphix::behavior_planner
