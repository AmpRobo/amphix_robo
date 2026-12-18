// Copyright (c) Amphibious Robotics.
// Quintic Hermite spline trajectory implementation.

#include "asr_sdm_trajectory_optimizer/quintic_hermite_traj.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace amphix
{

namespace
{

/* Gram matrix of the degree-2 Bernstein basis on [0, 1]. */
constexpr double kJerkGram[3][3] = {
  {1.0 / 5.0, 1.0 / 10.0, 1.0 / 30.0},
  {1.0 / 10.0, 2.0 / 15.0, 1.0 / 10.0},
  {1.0 / 30.0, 1.0 / 10.0, 1.0 / 5.0},
};

}  // namespace

BernsteinTable::BernsteinTable(double tau)
{
  const double s = 1.0 - tau;
  const double t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau;
  const double s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;

  b5[0] = s5;
  b5[1] = 5.0 * tau * s4;
  b5[2] = 10.0 * t2 * s3;
  b5[3] = 10.0 * t3 * s2;
  b5[4] = 5.0 * t4 * s;
  b5[5] = t5;

  b4[0] = s4;
  b4[1] = 4.0 * tau * s3;
  b4[2] = 6.0 * t2 * s2;
  b4[3] = 4.0 * t3 * s;
  b4[4] = t4;

  b3[0] = s3;
  b3[1] = 3.0 * tau * s2;
  b3[2] = 3.0 * t2 * s;
  b3[3] = t3;

  b2[0] = s2;
  b2[1] = 2.0 * tau * s;
  b2[2] = t2;
}

BezierPoints hermiteToBezier(const HermiteKnot & k0, const HermiteKnot & k1, double T)
{
  const double T2 = T * T;
  BezierPoints c;
  c.col(0) = k0.p;
  c.col(1) = k0.p + (T / 5.0) * k0.v;
  c.col(2) = k0.p + (2.0 * T / 5.0) * k0.v + (T2 / 20.0) * k0.a;
  c.col(3) = k1.p - (2.0 * T / 5.0) * k1.v + (T2 / 20.0) * k1.a;
  c.col(4) = k1.p - (T / 5.0) * k1.v;
  c.col(5) = k1.p;
  return c;
}

double bezierJerkIntegral(const BezierPoints & c, double T, BezierPoints * grad_c)
{
  Eigen::Vector3d diff[3];
  for (int m = 0; m < 3; ++m) {
    diff[m] = c.col(m + 3) - 3.0 * c.col(m + 2) + 3.0 * c.col(m + 1) - c.col(m);
  }

  const double T2 = T * T;
  const double scale = 3600.0 / (T2 * T2 * T);

  double sum = 0.0;
  for (int m = 0; m < 3; ++m) {
    for (int n = 0; n < 3; ++n) sum += kJerkGram[m][n] * diff[m].dot(diff[n]);
  }

  if (grad_c != nullptr) {
    grad_c->setZero();
    for (int m = 0; m < 3; ++m) {
      Eigen::Vector3d g = Eigen::Vector3d::Zero();
      for (int n = 0; n < 3; ++n) g += kJerkGram[m][n] * diff[n];
      g *= 2.0 * scale;
      grad_c->col(m + 3) += g;
      grad_c->col(m + 2) -= 3.0 * g;
      grad_c->col(m + 1) += 3.0 * g;
      grad_c->col(m) -= g;
    }
  }

  return scale * sum;
}

QuinticHermiteTraj::QuinticHermiteTraj(
  std::vector<HermiteKnot> knots, std::vector<double> durations)
{
  reset(std::move(knots), std::move(durations));
}

void QuinticHermiteTraj::reset(std::vector<HermiteKnot> knots, std::vector<double> durations)
{
  knots_ = std::move(knots);
  durations_ = std::move(durations);
  total_time_ = 0.0;
  for (const double T : durations_) total_time_ += T;
}

bool QuinticHermiteTraj::valid() const
{
  if (durations_.empty() || knots_.size() != durations_.size() + 1) return false;
  for (const double T : durations_) {
    if (!(T > 0.0) || !std::isfinite(T)) return false;
  }
  return true;
}

BezierPoints QuinticHermiteTraj::bezierPoints(int seg) const
{
  return hermiteToBezier(knots_[seg], knots_[seg + 1], durations_[seg]);
}

int QuinticHermiteTraj::locate(double t, double & tau) const
{
  const int last = segmentNum() - 1;
  t = std::max(0.0, t);
  for (int s = 0; s < last; ++s) {
    if (t <= durations_[s]) {
      tau = t / durations_[s];
      return s;
    }
    t -= durations_[s];
  }
  tau = std::min(1.0, t / durations_[last]);
  return last;
}

void QuinticHermiteTraj::evaluate(
  double t, Eigen::Vector3d * pos, Eigen::Vector3d * vel, Eigen::Vector3d * acc,
  Eigen::Vector3d * jerk) const
{
  double tau = 0.0;
  const int s = locate(t, tau);
  const double T = durations_[s];
  const BezierPoints c = bezierPoints(s);
  const BernsteinTable b(tau);

  if (pos != nullptr) {
    pos->setZero();
    for (int k = 0; k < 6; ++k) *pos += b.b5[k] * c.col(k);
  }
  if (vel != nullptr) {
    vel->setZero();
    for (int k = 0; k < 5; ++k) *vel += b.b4[k] * (c.col(k + 1) - c.col(k));
    *vel *= 5.0 / T;
  }
  if (acc != nullptr) {
    acc->setZero();
    for (int k = 0; k < 4; ++k) {
      *acc += b.b3[k] * (c.col(k + 2) - 2.0 * c.col(k + 1) + c.col(k));
    }
    *acc *= 20.0 / (T * T);
  }
  if (jerk != nullptr) {
    jerk->setZero();
    for (int k = 0; k < 3; ++k) {
      *jerk += b.b2[k] * (c.col(k + 3) - 3.0 * c.col(k + 2) + 3.0 * c.col(k + 1) - c.col(k));
    }
    *jerk *= 60.0 / (T * T * T);
  }
}

Eigen::Vector3d QuinticHermiteTraj::position(double t) const
{
  Eigen::Vector3d p;
  evaluate(t, &p);
  return p;
}

Eigen::Vector3d QuinticHermiteTraj::velocity(double t) const
{
  Eigen::Vector3d v;
  evaluate(t, nullptr, &v);
  return v;
}

Eigen::Vector3d QuinticHermiteTraj::acceleration(double t) const
{
  Eigen::Vector3d a;
  evaluate(t, nullptr, nullptr, &a);
  return a;
}

Eigen::Vector3d QuinticHermiteTraj::jerk(double t) const
{
  Eigen::Vector3d j;
  evaluate(t, nullptr, nullptr, nullptr, &j);
  return j;
}

double QuinticHermiteTraj::jerkIntegral() const
{
  double sum = 0.0;
  for (int s = 0; s < segmentNum(); ++s) sum += bezierJerkIntegral(bezierPoints(s), durations_[s]);
  return sum;
}

double QuinticHermiteTraj::length(double dt) const
{
  dt = std::max(dt, 1.0e-4);
  double len = 0.0;
  double t0 = 0.0;
  for (int s = 0; s < segmentNum(); ++s) {
    const double T = durations_[s];
    const int n = std::max(1, static_cast<int>(std::ceil(T / dt)));
    Eigen::Vector3d prev = position(t0);
    for (int i = 1; i <= n; ++i) {
      const Eigen::Vector3d cur = position(t0 + T * static_cast<double>(i) / n);
      len += (cur - prev).norm();
      prev = cur;
    }
    t0 += T;
  }
  return len;
}

}  // namespace amphix
