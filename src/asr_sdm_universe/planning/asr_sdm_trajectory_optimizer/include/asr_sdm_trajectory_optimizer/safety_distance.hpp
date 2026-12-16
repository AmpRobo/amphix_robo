// Copyright (c) Amphibious Robotics.
// Velocity-dependent safety distance shared by the planning modules.

#ifndef ASR_SDM_TRAJECTORY_OPTIMIZER__SAFETY_DISTANCE_HPP_
#define ASR_SDM_TRAJECTORY_OPTIMIZER__SAFETY_DISTANCE_HPP_

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

namespace amphix
{

/* Clearance the robot needs while moving at speed v:
 *
 *   d_req(v) = robot_radius + min_margin + time_headway * |v|
 *
 * Being close to an obstacle is not a violation by itself; being close while
 * moving fast is. Read the other way round, a clearance d allows at most
 *
 *   v_max(d) = (d - robot_radius - min_margin) / time_headway
 *
 * time_headway = 0 falls back to a fixed threshold of robot_radius + min_margin. */
struct SafetyDistance
{
  double robot_radius = 0.10;  // [m] body radius, measured from the trajectory point
  double min_margin = 0.05;    // [m] margin kept even at standstill
  double time_headway = 0.5;   // [s] extra clearance per m/s of speed

  // Clearance required at standstill.
  double minClearance() const { return robot_radius + min_margin; }

  double required(double speed) const { return minClearance() + time_headway * std::fabs(speed); }

  // Largest speed the clearance dist allows. Negative inside minClearance(),
  // where no speed is safe.
  double maxSpeed(double dist) const
  {
    if (time_headway <= 0.0) {
      return dist >= minClearance() ? std::numeric_limits<double>::infinity()
                                    : -std::numeric_limits<double>::infinity();
    }
    return (dist - minClearance()) / time_headway;
  }

  bool violated(double dist, double speed) const { return dist < required(speed); }

  // Reads safety.robot_radius, safety.min_margin and safety.time_headway,
  // declaring them first if no other module has.
  static SafetyDistance fromParams(const std::shared_ptr<rclcpp::Node> & nh)
  {
    const auto get = [&nh](const std::string & name, double default_value) {
      if (!nh->has_parameter(name)) nh->declare_parameter(name, default_value);
      return nh->get_parameter(name).as_double();
    };

    SafetyDistance safety;
    safety.robot_radius = std::max(0.0, get("safety.robot_radius", safety.robot_radius));
    safety.min_margin = std::max(0.0, get("safety.min_margin", safety.min_margin));
    safety.time_headway = std::max(0.0, get("safety.time_headway", safety.time_headway));
    return safety;
  }
};

}  // namespace amphix

#endif  // ASR_SDM_TRAJECTORY_OPTIMIZER__SAFETY_DISTANCE_HPP_
