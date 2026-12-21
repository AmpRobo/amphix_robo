// Copyright (c) Amphibious Robotics.
// Quintic Hermite spline trajectory.

#ifndef _QUINTIC_HERMITE_TRAJ_H_
#define _QUINTIC_HERMITE_TRAJ_H_

#include <Eigen/Eigen>

#include <vector>

namespace amphix
{

/* State of the trajectory at one knot. Unlike a B-spline control point, every
 * field is the actual position, velocity and acceleration the trajectory takes
 * there, so a boundary condition or a waypoint is set by writing it. */
struct HermiteKnot
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d a = Eigen::Vector3d::Zero();
};

/* Bernstein basis of degrees 5 down to 2 at one normalized time, enough to
 * evaluate a quintic Bezier segment up to its third derivative. */
struct BernsteinTable
{
  double b5[6];
  double b4[5];
  double b3[4];
  double b2[3];

  explicit BernsteinTable(double tau);
};

/* Quintic Bezier control points c_0..c_5 (columns) of the segment that joins
 * knot k0 to knot k1 in duration T. The map is linear in the knot states:
 *   c0 = p0                         c5 = p1
 *   c1 = p0 + T/5 v0                c4 = p1 - T/5 v1
 *   c2 = p0 + 2T/5 v0 + T^2/20 a0   c3 = p1 - 2T/5 v1 + T^2/20 a1 */
using BezierPoints = Eigen::Matrix<double, 3, 6>;
BezierPoints hermiteToBezier(const HermiteKnot & k0, const HermiteKnot & k1, double T);

/* Piecewise quintic trajectory whose knots carry position, velocity and
 * acceleration. Neighbouring segments share their knot state, so the curve is
 * C2 by construction, and each segment depends on its two knots and its own
 * duration only. */
class QuinticHermiteTraj
{
public:
  QuinticHermiteTraj() = default;
  QuinticHermiteTraj(std::vector<HermiteKnot> knots, std::vector<double> durations);

  void reset(std::vector<HermiteKnot> knots, std::vector<double> durations);

  /* At least one segment, one more knot than durations and every duration
   * positive. */
  bool valid() const;

  int segmentNum() const { return static_cast<int>(durations_.size()); }
  double totalTime() const { return total_time_; }
  const std::vector<HermiteKnot> & knots() const { return knots_; }
  const std::vector<double> & durations() const { return durations_; }

  const HermiteKnot & startState() const { return knots_.front(); }
  const HermiteKnot & endState() const { return knots_.back(); }

  BezierPoints bezierPoints(int seg) const;

  /* t is clamped to [0, totalTime()]. Any of the outputs may be null. */
  void evaluate(
    double t, Eigen::Vector3d * pos, Eigen::Vector3d * vel = nullptr,
    Eigen::Vector3d * acc = nullptr, Eigen::Vector3d * jerk = nullptr) const;

  Eigen::Vector3d position(double t) const;
  Eigen::Vector3d velocity(double t) const;
  Eigen::Vector3d acceleration(double t) const;
  Eigen::Vector3d jerk(double t) const;

  /* Exact integral of the squared jerk norm over the whole trajectory. */
  double jerkIntegral() const;

  /* Arc length, summed over chords of at most dt seconds. */
  double length(double dt = 0.05) const;

private:
  /* Segment holding t, and the normalized time inside it. */
  int locate(double t, double & tau) const;

  std::vector<HermiteKnot> knots_;
  std::vector<double> durations_;
  double total_time_ = 0.0;
};

/* Closed-form squared-jerk integral of one quintic Bezier segment of duration
 * T: (3600 / T^5) * sum_mn G_mn <D_m, D_n>, where D_m are the third forward
 * differences of the control points and G is the Gram matrix of the degree-2
 * Bernstein basis. When grad_c is not null the gradient with respect to the
 * control points is written there. */
double bezierJerkIntegral(const BezierPoints & c, double T, BezierPoints * grad_c = nullptr);

}  // namespace amphix

#endif
