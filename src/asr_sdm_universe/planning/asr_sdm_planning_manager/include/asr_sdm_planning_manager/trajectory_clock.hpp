// Copyright (c) Amphibious Robotics.
// Speed decisions of the behavior planner applied as time scaling of the trajectory.

#ifndef _TRAJECTORY_CLOCK_HPP_
#define _TRAJECTORY_CLOCK_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace amphix
{

/* What the behavior planner's last command asks of the trajectory. */
struct SpeedDecision
{
  enum class Type {
    Limit,     // no faster than `speed`; 0 brakes to a stop
    Unscaled,  // the trajectory at its own speed
    HardStop   // stop at once, without a braking ramp
  };
  Type type = Type::Limit;
  double speed = 0.0;  // [m/s], for Limit
};

/* The last behavior planner command, reduced to what the decision needs. */
struct SpeedCommandState
{
  /* Search and goal come from a decision about a path; Stop stands for the
   * modes without a usable path or odometry. */
  enum class Mode { Search, Goal, EmergencyStop, Stop };

  bool received = false;
  Mode mode = Mode::Stop;
  double target_speed = 0.0;
  double age = 0.0;  // [s] since it was received
  /* Whether it was decided on the reference path of the trajectory being
   * executed and, if not, how far behind it is [s]. */
  bool path_matches = false;
  double mismatch_age = 0.0;
};

/* A command that is missing or older than `timeout` brakes to a stop: without
 * a decision nobody watches the agents. After a new reference path the planner
 * needs a cycle to catch up. Until then a speed decided on the previous path
 * still holds, since both paths start at the robot, but "goal reached" does
 * not: it was about the previous goal. */
inline SpeedDecision decideSpeed(const SpeedCommandState & cmd, double timeout)
{
  const SpeedDecision stop{SpeedDecision::Type::Limit, 0.0};
  if (!cmd.received || !(cmd.age <= timeout)) return stop;
  switch (cmd.mode) {
    case SpeedCommandState::Mode::EmergencyStop:
      return {SpeedDecision::Type::HardStop, 0.0};
    case SpeedCommandState::Mode::Goal:
      /* The trajectory ends at rest by itself. Slowing it down here would keep
       * it from ever reaching its end, and the planner waiting for that. */
      return cmd.path_matches ? SpeedDecision{SpeedDecision::Type::Unscaled, 0.0} : stop;
    case SpeedCommandState::Mode::Search:
      if (!cmd.path_matches && !(cmd.mismatch_age <= timeout)) return stop;
      if (!std::isfinite(cmd.target_speed)) return stop;
      return {SpeedDecision::Type::Limit, std::max(0.0, cmd.target_speed)};
    case SpeedCommandState::Mode::Stop:
      break;
  }
  return stop;
}

/* Trajectory time T, with dT/dt = rate in [0, 1]. Sampling a trajectory at T
 * instead of the wall time executes the same path more slowly:
 *   v = rate * v_ref,  a = rate^2 * a_ref + rate_dot * v_ref,  w = rate * w_ref
 * so the curvature, and with it the heading rate per metre, is unchanged, and
 * no velocity or turn-rate limit the trajectory keeps can be exceeded. */
class TrajectoryClock
{
public:
  struct Params
  {
    double acceleration = 0.3;  // [m/s^2] speeding back up
    double deceleration = 0.4;  // [m/s^2] braking
    /* [m/s] The rate limit is acceleration / speed; this keeps it finite where
     * the trajectory itself is slow. */
    double min_ref_speed = 0.1;
    /* [m/s] A target speed above this ends the hold of a hard stop. */
    double release_speed = 0.02;
  };

  TrajectoryClock() = default;
  explicit TrajectoryClock(const Params & params) : params_(params) {}

  void setParams(const Params & params) { params_ = params; }
  void setTime(std::int64_t nanoseconds) { time_ns_ = nanoseconds; }

  /* Advances by dt [s] of wall time. ref_speed is the speed of the trajectory
   * at the current T, before scaling. */
  void advance(const SpeedDecision & decision, double ref_speed, double dt)
  {
    /* Time going backwards (a simulated clock restarting) moves nothing. */
    if (!(dt > 0.0)) {
      rate_dot_ = 0.0;
      return;
    }

    const double previous = rate_;
    if (decision.type == SpeedDecision::Type::HardStop) {
      rate_ = 0.0;
      rate_dot_ = 0.0;
      held_ = true;
      return;
    }
    if (
      decision.type == SpeedDecision::Type::Unscaled || decision.speed > params_.release_speed) {
      held_ = false;
    }
    if (held_) {
      rate_ = 0.0;
      rate_dot_ = 0.0;
      return;
    }

    const double target = targetRate(decision, ref_speed);
    const double speed = std::max(std::fabs(ref_speed), params_.min_ref_speed);
    rate_ = std::clamp(
      target, previous - params_.deceleration / speed * dt,
      previous + params_.acceleration / speed * dt);
    rate_ = std::clamp(rate_, 0.0, 1.0);
    rate_dot_ = (rate_ - previous) / dt;
    time_ns_ += static_cast<std::int64_t>(std::llround(0.5 * (previous + rate_) * dt * 1.0e9));
  }

  /* A new trajectory that moves at new_speed where the old one moved at
   * old_speed [m/s], both before scaling: keep the speed really driven. */
  void changeTrajectory(double old_speed, double new_speed)
  {
    if (!(new_speed > 1.0e-6) || !std::isfinite(old_speed)) return;
    rate_ = std::clamp(rate_ * std::max(0.0, old_speed) / new_speed, 0.0, 1.0);
  }

  std::int64_t nanoseconds() const { return time_ns_; }
  double rate() const { return rate_; }
  double rateDot() const { return rate_dot_; }

  /* True from a hard stop until the planner asks to move again. Until then the
   * controller must not close its position error to the frozen reference: that
   * would creep towards the agent the robot stopped for. */
  bool held() const { return held_; }

private:
  static double targetRate(const SpeedDecision & decision, double ref_speed)
  {
    if (decision.type == SpeedDecision::Type::Unscaled) return 1.0;
    if (decision.speed <= 0.0) return 0.0;
    const double speed = std::fabs(ref_speed);
    return decision.speed >= speed ? 1.0 : decision.speed / speed;
  }

  Params params_;
  std::int64_t time_ns_ = 0;
  double rate_ = 0.0;
  double rate_dot_ = 0.0;
  bool held_ = false;
};

}  // namespace amphix

#endif
