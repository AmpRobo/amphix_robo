// Copyright (c) Amphibious Robotics.
// Joint space-time optimizer for quintic Hermite trajectories.

#include "asr_sdm_trajectory_optimizer/hermite_optimizer.h"

#include <asr_sdm_lbfgs_solver/lbfgs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace amphix
{

namespace
{

/* Below this horizontal speed the tangent carries no usable heading, so the
 * heading-rate terms skip the sample; it matches the B-spline optimizer. */
constexpr double kMinHeadingSpeed = 0.02;
constexpr double kTangentEps = 1.0e-4;
/* Returned in place of a non-finite cost so the line search backs off. */
constexpr double kInvalidCost = 1.0e20;

template <typename T>
T declareGet(const std::shared_ptr<rclcpp::Node> & nh, const std::string & name, T default_value)
{
  if (!nh->has_parameter(name)) nh->declare_parameter(name, default_value);
  return nh->get_parameter(name).get_value<T>();
}

/* Bernstein value with the convention B_r = 0 outside 0..n. */
inline double bern(const double * b, int n, int r)
{
  return (r < 0 || r > n) ? 0.0 : b[r];
}

/* One-sided quadratic hinge on a quantity normalized by its limit: adds
 * weight * e^2 for e = value / limit - 1 > 0 into cost and returns
 * d(weight * e^2) / d(value), or zero when inactive. */
inline double overLimit(double value, double limit, double weight, double & cost)
{
  const double e = value / limit - 1.0;
  if (e <= 0.0) return 0.0;
  cost += weight * e * e;
  return 2.0 * weight * e / limit;
}

}  // namespace

HermiteOptimizer::Params HermiteOptimizer::Params::fromNode(
  const std::shared_ptr<rclcpp::Node> & nh)
{
  Params p;
  p.max_vel = declareGet<double>(nh, "manager.max_vel", p.max_vel);
  p.max_acc = declareGet<double>(nh, "manager.max_acc", p.max_acc);
  p.max_jerk = declareGet<double>(nh, "manager.max_jerk", p.max_jerk);
  p.nonholonomic = declareGet<bool>(nh, "manager.nonholonomic", p.nonholonomic);
  p.max_yaw_rate = declareGet<double>(nh, "manager.max_yaw_rate", p.max_yaw_rate);
  p.max_pitch_rate = declareGet<double>(nh, "manager.max_pitch_rate", p.max_pitch_rate);
  p.min_vel = declareGet<double>(nh, "manager.min_vel", p.min_vel);

  p.dist0 = declareGet<double>(nh, "hermite.dist0", p.dist0);
  p.w_time = declareGet<double>(nh, "hermite.w_time", p.w_time);
  p.w_smooth = declareGet<double>(nh, "hermite.w_smooth", p.w_smooth);
  p.w_guide = declareGet<double>(nh, "hermite.w_guide", p.w_guide);
  p.w_dist = declareGet<double>(nh, "hermite.w_dist", p.w_dist);
  p.w_vel = declareGet<double>(nh, "hermite.w_vel", p.w_vel);
  p.w_acc = declareGet<double>(nh, "hermite.w_acc", p.w_acc);
  p.w_jerk = declareGet<double>(nh, "hermite.w_jerk", p.w_jerk);
  p.w_yaw_rate = declareGet<double>(nh, "hermite.w_yaw_rate", p.w_yaw_rate);
  p.w_pitch_rate = declareGet<double>(nh, "hermite.w_pitch_rate", p.w_pitch_rate);
  p.w_min_vel = declareGet<double>(nh, "hermite.w_min_vel", p.w_min_vel);
  p.samples_per_seg =
    static_cast<int>(declareGet<int64_t>(nh, "hermite.samples_per_seg", p.samples_per_seg));
  p.max_iterations =
    static_cast<int>(declareGet<int64_t>(nh, "hermite.max_iterations", p.max_iterations));
  p.max_time = declareGet<double>(nh, "hermite.max_time", p.max_time);
  p.line_search = static_cast<int>(declareGet<int64_t>(nh, "hermite.line_search", p.line_search));
  p.max_restarts =
    static_cast<int>(declareGet<int64_t>(nh, "hermite.max_restarts", p.max_restarts));
  p.stop_delta = declareGet<double>(nh, "hermite.stop_delta", p.stop_delta);
  p.stop_past = static_cast<int>(declareGet<int64_t>(nh, "hermite.stop_past", p.stop_past));
  p.seg_length = declareGet<double>(nh, "hermite.seg_length", p.seg_length);
  p.init_speed_ratio = declareGet<double>(nh, "hermite.init_speed_ratio", p.init_speed_ratio);
  return p;
}

double HermiteOptimizer::sigmaToTime(double sigma, double * dT_dsigma)
{
  if (sigma > 0.0) {
    if (dT_dsigma != nullptr) *dT_dsigma = sigma + 1.0;
    return 0.5 * sigma * sigma + sigma + 1.0;
  }
  const double den = sigma * sigma - 2.0 * sigma + 2.0;
  if (dT_dsigma != nullptr) *dT_dsigma = (4.0 - 4.0 * sigma) / (den * den);
  return 2.0 / den;
}

double HermiteOptimizer::timeToSigma(double T)
{
  T = std::max(T, 1.0e-6);
  return T >= 1.0 ? std::sqrt(2.0 * T - 1.0) - 1.0 : 1.0 - std::sqrt(2.0 / T - 1.0);
}

QuinticHermiteTraj HermiteOptimizer::initialGuess(
  const std::vector<Eigen::Vector3d> & path, const HermiteKnot & start, const HermiteKnot & end,
  double seg_length, double ref_speed, std::vector<Eigen::Vector3d> * interior)
{
  std::vector<Eigen::Vector3d> pts = path;
  if (pts.size() < 2) pts = {start.p, end.p};
  pts.front() = start.p;
  pts.back() = end.p;

  std::vector<double> arc(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i) arc[i] = arc[i - 1] + (pts[i] - pts[i - 1]).norm();
  const double total = arc.back();

  const int seg_num =
    total < 1.0e-6 ? 1
                   : std::max(2, static_cast<int>(std::ceil(total / std::max(seg_length, 1.0e-3))));
  ref_speed = std::max(ref_speed, 1.0e-3);
  const double seg_time = std::max(0.05, total / seg_num / ref_speed);

  std::vector<HermiteKnot> knots(seg_num + 1);
  knots.front() = start;
  knots.back() = end;

  /* interior knots, evenly spread by arc length along the polyline */
  size_t edge = 1;
  for (int i = 1; i < seg_num; ++i) {
    const double s = total * static_cast<double>(i) / seg_num;
    while (edge + 1 < pts.size() && arc[edge] < s) ++edge;
    const double span = arc[edge] - arc[edge - 1];
    const double ratio = span > 1.0e-9 ? (s - arc[edge - 1]) / span : 0.0;
    knots[i].p = pts[edge - 1] + ratio * (pts[edge] - pts[edge - 1]);
  }

  std::vector<double> durations(seg_num, seg_time);
  for (int i = 1; i < seg_num; ++i) {
    knots[i].v = (knots[i + 1].p - knots[i - 1].p) / (durations[i - 1] + durations[i]);
    knots[i].a.setZero();
  }

  if (interior != nullptr) {
    interior->clear();
    for (int i = 1; i < seg_num; ++i) interior->push_back(knots[i].p);
  }

  return QuinticHermiteTraj(std::move(knots), std::move(durations));
}

std::vector<double> HermiteOptimizer::setProblem(const QuinticHermiteTraj & traj)
{
  seg_num_ = traj.segmentNum();
  variable_num_ = 9 * (seg_num_ - 1) + seg_num_;
  start_ = traj.startState();
  end_ = traj.endState();
  start_slow_ = params_.min_vel > 0.0 && start_.v.norm() < params_.min_vel;
  end_slow_ = params_.min_vel > 0.0 && end_.v.norm() < params_.min_vel;

  knots_.assign(seg_num_ + 1, HermiteKnot());
  T_.assign(seg_num_, 0.0);
  dT_dsigma_.assign(seg_num_, 0.0);
  gp_.assign(seg_num_ + 1, Eigen::Vector3d::Zero());
  gv_.assign(seg_num_ + 1, Eigen::Vector3d::Zero());
  ga_.assign(seg_num_ + 1, Eigen::Vector3d::Zero());
  gT_.assign(seg_num_, 0.0);

  std::vector<double> x(variable_num_, 0.0);
  const std::vector<double> & T = traj.durations();
  for (int i = 1; i < seg_num_; ++i) {
    const double tbar = 0.5 * (T[i - 1] + T[i]);
    const HermiteKnot & k = traj.knots()[i];
    double * xi = x.data() + 9 * (i - 1);
    Eigen::Map<Eigen::Vector3d>{xi} = k.p;
    Eigen::Map<Eigen::Vector3d>{xi + 3} = tbar * k.v;
    Eigen::Map<Eigen::Vector3d>{xi + 6} = tbar * tbar * k.a;
  }
  for (int s = 0; s < seg_num_; ++s) x[9 * (seg_num_ - 1) + s] = timeToSigma(T[s]);
  return x;
}

QuinticHermiteTraj HermiteOptimizer::decode(const double * x) const
{
  std::vector<double> T(seg_num_);
  const double * sigma = x + 9 * (seg_num_ - 1);
  for (int s = 0; s < seg_num_; ++s) T[s] = sigmaToTime(sigma[s]);

  std::vector<HermiteKnot> knots(seg_num_ + 1);
  knots.front() = start_;
  knots.back() = end_;
  for (int i = 1; i < seg_num_; ++i) {
    const double tbar = 0.5 * (T[i - 1] + T[i]);
    const double * xi = x + 9 * (i - 1);
    knots[i].p = Eigen::Map<const Eigen::Vector3d>(xi);
    knots[i].v = Eigen::Map<const Eigen::Vector3d>(xi + 3) / tbar;
    knots[i].a = Eigen::Map<const Eigen::Vector3d>(xi + 6) / (tbar * tbar);
  }
  return QuinticHermiteTraj(std::move(knots), std::move(T));
}

double HermiteOptimizer::cost(const double * x, double * grad, CostTerms * terms_out)
{
  CostTerms terms;
  const int M = seg_num_;

  /* decode */
  const double * sigma = x + 9 * (M - 1);
  for (int s = 0; s < M; ++s) T_[s] = sigmaToTime(sigma[s], &dT_dsigma_[s]);

  knots_.front() = start_;
  knots_.back() = end_;
  for (int i = 1; i < M; ++i) {
    const double tbar = 0.5 * (T_[i - 1] + T_[i]);
    const double * xi = x + 9 * (i - 1);
    knots_[i].p = Eigen::Map<const Eigen::Vector3d>(xi);
    knots_[i].v = Eigen::Map<const Eigen::Vector3d>(xi + 3) / tbar;
    knots_[i].a = Eigen::Map<const Eigen::Vector3d>(xi + 6) / (tbar * tbar);
  }

  std::fill(gp_.begin(), gp_.end(), Eigen::Vector3d::Zero());
  std::fill(gv_.begin(), gv_.end(), Eigen::Vector3d::Zero());
  std::fill(ga_.begin(), ga_.end(), Eigen::Vector3d::Zero());
  std::fill(gT_.begin(), gT_.end(), 0.0);

  /* travel time */
  for (int s = 0; s < M; ++s) {
    terms.time += params_.w_time * T_[s];
    gT_[s] += params_.w_time;
  }

  /* topological guide on the interior knot positions */
  if (params_.w_guide > 0.0 && static_cast<int>(guide_pts_.size()) == M - 1) {
    for (int i = 1; i < M; ++i) {
      const Eigen::Vector3d d = knots_[i].p - guide_pts_[i - 1];
      terms.guide += params_.w_guide * d.squaredNorm();
      gp_[i] += 2.0 * params_.w_guide * d;
    }
  }

  /* per-segment terms, evaluated on the Bezier form and mapped back onto the
   * two knots and the duration of the segment */
  for (int s = 0; s < M; ++s) {
    const double T = T_[s];
    const HermiteKnot & k0 = knots_[s];
    const HermiteKnot & k1 = knots_[s + 1];
    const BezierPoints c = hermiteToBezier(k0, k1, T);

    BezierPoints gc = BezierPoints::Zero();
    double dT = 0.0;  // explicit derivative at fixed control points

    if (params_.w_smooth > 0.0) {
      BezierPoints gs;
      const double jerk = bezierJerkIntegral(c, T, &gs);
      terms.smooth += params_.w_smooth * jerk;
      gc += params_.w_smooth * gs;
      dT += -5.0 / T * params_.w_smooth * jerk;
    }

    sampleCost(s, c, T, gc, dT, terms);

    const double T2 = T * T;
    gp_[s] += gc.col(0) + gc.col(1) + gc.col(2);
    gv_[s] += (T / 5.0) * gc.col(1) + (2.0 * T / 5.0) * gc.col(2);
    ga_[s] += (T2 / 20.0) * gc.col(2);
    gp_[s + 1] += gc.col(3) + gc.col(4) + gc.col(5);
    gv_[s + 1] += -(2.0 * T / 5.0) * gc.col(3) - (T / 5.0) * gc.col(4);
    ga_[s + 1] += (T2 / 20.0) * gc.col(3);

    gT_[s] += dT + gc.col(1).dot(k0.v / 5.0) + gc.col(2).dot(2.0 * k0.v / 5.0 + T * k0.a / 10.0) +
              gc.col(3).dot(-2.0 * k1.v / 5.0 + T * k1.a / 10.0) + gc.col(4).dot(-k1.v / 5.0);
  }

  double total = terms.total();
  if (!std::isfinite(total)) total = kInvalidCost;

  if (grad != nullptr) {
    /* interior knots: physical gradients onto the scaled variables, and the
     * dependence of the scale Tbar_i on the two adjoining durations */
    for (int i = 1; i < M; ++i) {
      const double tbar = 0.5 * (T_[i - 1] + T_[i]);
      double * gi = grad + 9 * (i - 1);
      Eigen::Map<Eigen::Vector3d>{gi} = gp_[i];
      Eigen::Map<Eigen::Vector3d>{gi + 3} = gv_[i] / tbar;
      Eigen::Map<Eigen::Vector3d>{gi + 6} = ga_[i] / (tbar * tbar);

      const double dtbar = -(gv_[i].dot(knots_[i].v) + 2.0 * ga_[i].dot(knots_[i].a)) / tbar;
      gT_[i - 1] += 0.5 * dtbar;
      gT_[i] += 0.5 * dtbar;
    }
    double * gsigma = grad + 9 * (M - 1);
    for (int s = 0; s < M; ++s) gsigma[s] = gT_[s] * dT_dsigma_[s];

    for (int n = 0; n < variable_num_; ++n) {
      if (!std::isfinite(grad[n])) grad[n] = 0.0;
    }
  }

  if (terms_out != nullptr) *terms_out = terms;
  return total;
}

void HermiteOptimizer::sampleCost(
  int seg, const BezierPoints & c, double T, BezierPoints & grad_c, double & dT, CostTerms & terms)
{
  const Params & P = params_;
  const int kappa = std::max(1, P.samples_per_seg);
  const double T2 = T * T, T3 = T2 * T;

  const bool use_dist = distance_fn_ && P.w_dist > 0.0 && P.dist0 > 0.0;
  const bool use_vel = P.w_vel > 0.0 && P.max_vel > 0.0;
  const bool use_acc = P.w_acc > 0.0 && P.max_acc > 0.0;
  const bool use_jerk = P.w_jerk > 0.0 && P.max_jerk > 0.0;
  const bool use_yaw = P.nonholonomic && P.w_yaw_rate > 0.0 && P.max_yaw_rate > 0.0;
  const bool use_pitch = P.nonholonomic && P.w_pitch_rate > 0.0 && P.max_pitch_rate > 0.0;
  const bool use_min_vel = P.nonholonomic && P.w_min_vel > 0.0 && P.min_vel > 0.0 &&
                           !(seg == 0 && start_slow_) && !(seg == seg_num_ - 1 && end_slow_);

  /* differences of the control points, shared by every sample */
  Eigen::Vector3d d1[5], d2[4], d3[3];
  for (int k = 0; k < 5; ++k) d1[k] = c.col(k + 1) - c.col(k);
  for (int k = 0; k < 4; ++k) d2[k] = d1[k + 1] - d1[k];
  for (int k = 0; k < 3; ++k) d3[k] = d2[k + 1] - d2[k];

  for (int j = 0; j <= kappa; ++j) {
    /* the fixed boundary states cannot be changed, so skip them */
    if (seg == 0 && j == 0) continue;
    if (seg == seg_num_ - 1 && j == kappa) continue;

    /* neighbouring segments share their end samples: count each once */
    const double wj = (j == 0 || j == kappa) ? 0.5 : 1.0;
    const BernsteinTable b(static_cast<double>(j) / kappa);

    Eigen::Vector3d pos = Eigen::Vector3d::Zero(), vel = Eigen::Vector3d::Zero(),
                    acc = Eigen::Vector3d::Zero(), jrk = Eigen::Vector3d::Zero();
    for (int k = 0; k < 6; ++k) pos += b.b5[k] * c.col(k);
    for (int k = 0; k < 5; ++k) vel += b.b4[k] * d1[k];
    for (int k = 0; k < 4; ++k) acc += b.b3[k] * d2[k];
    for (int k = 0; k < 3; ++k) jrk += b.b2[k] * d3[k];
    vel *= 5.0 / T;
    acc *= 20.0 / T2;
    jrk *= 60.0 / T3;

    Eigen::Vector3d lx = Eigen::Vector3d::Zero(), lv = Eigen::Vector3d::Zero(),
                    la = Eigen::Vector3d::Zero(), lj = Eigen::Vector3d::Zero();

    if (use_dist) {
      double dist = 0.0;
      Eigen::Vector3d dgrad = Eigen::Vector3d::Zero();
      if (distance_fn_(pos, dist, dgrad) && std::isfinite(dist) && dist < P.dist0) {
        if (dgrad.norm() > 1.0e-4) dgrad.normalize();
        const double w = wj * P.w_dist;
        const double e = (P.dist0 - dist) / P.dist0;
        terms.dist += w * e * e;
        lx += -2.0 * w * e / P.dist0 * dgrad;
      }
    }

    if (use_vel) {
      const double vm2 = P.max_vel * P.max_vel;
      lv += 2.0 * overLimit(vel.squaredNorm(), vm2, wj * P.w_vel, terms.vel) * vel;
    }
    if (use_acc) {
      const double am2 = P.max_acc * P.max_acc;
      la += 2.0 * overLimit(acc.squaredNorm(), am2, wj * P.w_acc, terms.acc) * acc;
    }
    if (use_jerk) {
      const double jm2 = P.max_jerk * P.max_jerk;
      lj += 2.0 * overLimit(jrk.squaredNorm(), jm2, wj * P.w_jerk, terms.jerk) * jrk;
    }

    /* The body axis follows the tangent, so yaw = atan2(vy, vx) and
     * pitch = atan2(-vz, |v_xy|); their rates follow from v and a in closed
     * form, which ties the heading limits to the timing. */
    const double sxy2 = vel.x() * vel.x() + vel.y() * vel.y();
    if ((use_yaw || use_pitch) && sxy2 >= kMinHeadingSpeed * kMinHeadingSpeed) {
      const double vx = vel.x(), vy = vel.y(), vz = vel.z();
      const double ax = acc.x(), ay = acc.y(), az = acc.z();

      if (use_yaw) {
        const double rate = (vx * ay - vy * ax) / sxy2;
        const double dcost =
          overLimit(std::fabs(rate), P.max_yaw_rate, wj * P.w_yaw_rate, terms.yaw_rate);
        if (dcost != 0.0) {
          const double g = rate < 0.0 ? -dcost : dcost;
          lv += g * Eigen::Vector3d(
                      ay / sxy2 - 2.0 * rate * vx / sxy2, -ax / sxy2 - 2.0 * rate * vy / sxy2, 0.0);
          la += g * Eigen::Vector3d(-vy / sxy2, vx / sxy2, 0.0);
        }
      }

      if (use_pitch) {
        const double sxy = std::sqrt(sxy2);
        const double v2 = sxy2 + vz * vz;
        const double sdot = (vx * ax + vy * ay) / sxy;
        const double num = vz * sdot - sxy * az;
        const double rate = num / v2;
        const double dcost =
          overLimit(std::fabs(rate), P.max_pitch_rate, wj * P.w_pitch_rate, terms.pitch_rate);
        if (dcost != 0.0) {
          const double g = rate < 0.0 ? -dcost : dcost;
          const double dsdot_dvx = ax / sxy - sdot * vx / sxy2;
          const double dsdot_dvy = ay / sxy - sdot * vy / sxy2;
          const Eigen::Vector3d dnum_dv(
            vz * dsdot_dvx - az * vx / sxy, vz * dsdot_dvy - az * vy / sxy, sdot);
          const Eigen::Vector3d dnum_da(vz * vx / sxy, vz * vy / sxy, -sxy);
          lv += g * (dnum_dv / v2 - 2.0 * rate / v2 * vel);
          la += g * dnum_da / v2;
        }
      }
    }

    if (use_min_vel) {
      const double speed = vel.norm();
      if (speed < P.min_vel && speed > kTangentEps) {
        const double w = wj * P.w_min_vel;
        const double e = 1.0 - speed / P.min_vel;
        terms.min_vel += w * e * e;
        lv += -2.0 * w * e / (P.min_vel * speed) * vel;
      }
    }

    /* onto the control points: x = sum B5_k c_k, v = 5/T sum B4_k (c_k+1 - c_k),
     * a = 20/T^2 sum B3_k (second difference), j = 60/T^3 sum B2_k (third) */
    for (int k = 0; k < 6; ++k) {
      const double wx = b.b5[k];
      const double wv = 5.0 / T * (bern(b.b4, 4, k - 1) - bern(b.b4, 4, k));
      const double wa =
        20.0 / T2 * (bern(b.b3, 3, k - 2) - 2.0 * bern(b.b3, 3, k - 1) + bern(b.b3, 3, k));
      const double wjk = 60.0 / T3 *
                         (bern(b.b2, 2, k - 3) - 3.0 * bern(b.b2, 2, k - 2) +
                          3.0 * bern(b.b2, 2, k - 1) - bern(b.b2, 2, k));
      grad_c.col(k) += wx * lx + wv * lv + wa * la + wjk * lj;
    }

    /* v, a and j scale with 1/T, 1/T^2 and 1/T^3 at fixed control points */
    dT += -(lv.dot(vel) + 2.0 * la.dot(acc) + 3.0 * lj.dot(jrk)) / T;
  }
}

bool HermiteOptimizer::budgetExhausted(int /*iteration*/) const
{
  if (params_.max_time <= 0.0) return false;
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start_time_;
  return elapsed.count() >= params_.max_time;
}

bool HermiteOptimizer::optimize(const QuinticHermiteTraj & init, QuinticHermiteTraj & result)
{
  report_ = Report();
  if (!init.valid()) return false;

  std::vector<double> x = setProblem(init);
  start_time_ = std::chrono::steady_clock::now();

  best_x_ = x;
  best_cost_ = cost(x.data(), nullptr);
  report_.initial_cost = best_cost_;
  evaluations_ = 0;

  lbfgs::Parameters<double> lp;
  lp.epsilon = 1.0e-5;
  lp.past = std::max(1, params_.stop_past);
  lp.delta = std::max(0.0, params_.stop_delta);
  lp.linesearch = static_cast<lbfgs::LineSearch>(std::clamp(params_.line_search, 0, 3));

  const auto evaluate = [this](const double * xv, double * g, int n, double) {
    const double c = cost(xv, g);
    ++evaluations_;
    if (c < best_cost_) {
      best_cost_ = c;
      best_x_.assign(xv, xv + n);
    }
    return c;
  };
  const auto progress = [this](const lbfgs::Progress<double> & p) {
    return budgetExhausted(p.k) ? 1 : 0;
  };

  lbfgs::Result<double> res;
  for (;;) {
    if (params_.max_iterations > 0) {
      const int left = params_.max_iterations - report_.iterations;
      if (left <= 0) break;
      lp.max_iterations = left;
    }

    x = best_x_;
    res = lbfgs::minimize<double>(variable_num_, x.data(), evaluate, progress, lp);
    report_.iterations += res.iterations;

    /* Converged, out of budget or cancelled: done. Any other failure is the
     * line search giving up, which a fresh memory often gets past. */
    const bool stalled = !res.ok() && res.status != lbfgs::Status::Canceled &&
                         res.status != lbfgs::Status::MaximumIteration;
    if (!stalled || report_.restarts >= params_.max_restarts || budgetExhausted(0)) break;
    ++report_.restarts;
  }

  result = decode(best_x_.data());

  report_.evaluations = evaluations_;
  report_.solve_time =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time_).count();
  report_.final_cost = cost(best_x_.data(), nullptr, &report_.terms);
  report_.solver_status = static_cast<int>(res.status);
  report_.solver_ok = res.ok() || res.status == lbfgs::Status::Canceled ||
                      res.status == lbfgs::Status::MaximumIteration ||
                      res.status == lbfgs::Status::MaximumLineSearch;
  return true;
}

}  // namespace amphix
