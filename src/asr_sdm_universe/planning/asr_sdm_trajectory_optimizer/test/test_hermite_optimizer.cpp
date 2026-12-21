// Copyright (c) Amphibious Robotics.
// Tests for the quintic Hermite trajectory and its space-time optimizer.

#include <asr_sdm_trajectory_optimizer/hermite_optimizer.h>
#include <asr_sdm_trajectory_optimizer/quintic_hermite_traj.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace amphix
{
namespace
{

QuinticHermiteTraj randomTraj(int seg_num, std::mt19937 & rng)
{
  std::uniform_real_distribution<double> noise(-0.3, 0.3);
  std::uniform_real_distribution<double> dur(1.0, 2.0);

  std::vector<HermiteKnot> knots(seg_num + 1);
  std::vector<double> durations(seg_num);
  for (int i = 0; i <= seg_num; ++i) {
    knots[i].p = Eigen::Vector3d(1.0 * i + noise(rng), noise(rng), 1.0 + noise(rng));
    knots[i].v = Eigen::Vector3d(0.5 + noise(rng), noise(rng), noise(rng));
    knots[i].a = Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
  }
  for (double & T : durations) T = dur(rng);
  return QuinticHermiteTraj(knots, durations);
}

/* Signed distance to a sphere, the analytic stand-in for the ESDF. */
HermiteOptimizer::DistanceFn sphereDistance(const Eigen::Vector3d & center, double radius)
{
  return [center, radius](const Eigen::Vector3d & p, double & d, Eigen::Vector3d & g) {
    const Eigen::Vector3d r = p - center;
    const double n = r.norm();
    if (n < 1.0e-9) return false;
    d = n - radius;
    g = r / n;
    return true;
  };
}

/* Vertical cylinders (x, y, radius) sampled on a voxel grid and read back by
 * trilinear interpolation, the way EDTEnvironment::evaluateEDTWithGrad reads
 * the ESDF. Its gradient jumps at voxel faces, which the analytic sphere above
 * does not exercise. */
HermiteOptimizer::DistanceFn voxelForest(const std::vector<Eigen::Vector3d> & cyl, double res)
{
  const auto sdf = [cyl](const Eigen::Vector3d & p) {
    double d = 1.0e9;
    for (const Eigen::Vector3d & c : cyl)
      d = std::min(d, std::hypot(p.x() - c.x(), p.y() - c.y()) - c.z());
    return d;
  };
  return [sdf, res](const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) {
    const Eigen::Vector3d pm = pos - 0.5 * res * Eigen::Vector3d::Ones();
    const Eigen::Vector3d idx = (pm / res).array().floor();
    const Eigen::Vector3d base = (idx.array() + 0.5) * res;
    const Eigen::Vector3d diff = (pos - base) / res;
    double v[2][2][2];
    for (int x = 0; x < 2; ++x)
      for (int y = 0; y < 2; ++y)
        for (int z = 0; z < 2; ++z) v[x][y][z] = sdf(base + res * Eigen::Vector3d(x, y, z));
    const double v00 = (1 - diff(0)) * v[0][0][0] + diff(0) * v[1][0][0];
    const double v01 = (1 - diff(0)) * v[0][0][1] + diff(0) * v[1][0][1];
    const double v10 = (1 - diff(0)) * v[0][1][0] + diff(0) * v[1][1][0];
    const double v11 = (1 - diff(0)) * v[0][1][1] + diff(0) * v[1][1][1];
    const double v0 = (1 - diff(1)) * v00 + diff(1) * v10;
    const double v1 = (1 - diff(1)) * v01 + diff(1) * v11;
    dist = (1 - diff(2)) * v0 + diff(2) * v1;
    grad(2) = (v1 - v0) / res;
    grad(1) = ((1 - diff(2)) * (v10 - v00) + diff(2) * (v11 - v01)) / res;
    grad(0) = ((1 - diff(2)) * (1 - diff(1)) * (v[1][0][0] - v[0][0][0]) +
               (1 - diff(2)) * diff(1) * (v[1][1][0] - v[0][1][0]) +
               diff(2) * (1 - diff(1)) * (v[1][0][1] - v[0][0][1]) +
               diff(2) * diff(1) * (v[1][1][1] - v[0][1][1])) /
              res;
    return true;
  };
}

struct Profile
{
  double max_speed = 0.0;
  double max_acc = 0.0;
  double max_yaw_rate = 0.0;
  double min_speed = 1.0e9;
  double min_clearance = 1.0e9;
};

Profile profile(
  const QuinticHermiteTraj & traj, const HermiteOptimizer::DistanceFn & dist, double dt = 0.01)
{
  Profile out;
  for (double t = 0.0; t <= traj.totalTime(); t += dt) {
    Eigen::Vector3d p, v, a;
    traj.evaluate(t, &p, &v, &a);
    out.max_speed = std::max(out.max_speed, v.norm());
    out.min_speed = std::min(out.min_speed, v.norm());
    out.max_acc = std::max(out.max_acc, a.norm());
    const double sxy2 = v.x() * v.x() + v.y() * v.y();
    if (sxy2 > 1.0e-4) {
      out.max_yaw_rate =
        std::max(out.max_yaw_rate, std::fabs((v.x() * a.y() - v.y() * a.x()) / sxy2));
    }
    if (dist) {
      double d = 0.0;
      Eigen::Vector3d g;
      if (dist(p, d, g)) out.min_clearance = std::min(out.min_clearance, d);
    }
  }
  return out;
}

TEST(QuinticHermiteTraj, KnotStatesAreExactAndC2)
{
  std::mt19937 rng(7);
  const QuinticHermiteTraj traj = randomTraj(4, rng);
  ASSERT_TRUE(traj.valid());

  double t = 0.0;
  for (int i = 0; i <= traj.segmentNum(); ++i) {
    Eigen::Vector3d p, v, a;
    traj.evaluate(t, &p, &v, &a);
    const HermiteKnot & k = traj.knots()[i];
    EXPECT_LT((p - k.p).norm(), 1e-9) << "knot " << i;
    EXPECT_LT((v - k.v).norm(), 1e-9) << "knot " << i;
    EXPECT_LT((a - k.a).norm(), 1e-9) << "knot " << i;

    if (i > 0 && i < traj.segmentNum()) {
      /* one-sided limits on either side of an interior knot */
      const double eps = 1e-7;
      Eigen::Vector3d pl, vl, al, pr, vr, ar;
      traj.evaluate(t - eps, &pl, &vl, &al);
      traj.evaluate(t + eps, &pr, &vr, &ar);
      EXPECT_LT((pl - pr).norm(), 1e-5);
      EXPECT_LT((vl - vr).norm(), 1e-5);
      EXPECT_LT((al - ar).norm(), 1e-5);
    }
    if (i < traj.segmentNum()) t += traj.durations()[i];
  }
}

TEST(QuinticHermiteTraj, JerkIntegralMatchesQuadrature)
{
  std::mt19937 rng(11);
  const QuinticHermiteTraj traj = randomTraj(3, rng);

  /* midpoint rule inside each segment, never touching a knot where the jerk
   * jumps */
  double numeric = 0.0, t0 = 0.0;
  const int n = 4000;
  for (int s = 0; s < traj.segmentNum(); ++s) {
    const double T = traj.durations()[s];
    const double h = T / n;
    for (int i = 0; i < n; ++i) numeric += traj.jerk(t0 + (i + 0.5) * h).squaredNorm() * h;
    t0 += T;
  }
  EXPECT_NEAR(traj.jerkIntegral(), numeric, 1e-5 * std::max(1.0, numeric));
}

TEST(HermiteOptimizer, TimeMapIsSmoothAndInvertible)
{
  for (double sigma : {-3.0, -1.0, -0.2, 0.0, 0.3, 1.0, 4.0}) {
    double d = 0.0;
    const double T = HermiteOptimizer::sigmaToTime(sigma, &d);
    EXPECT_GT(T, 0.0);
    EXPECT_NEAR(HermiteOptimizer::timeToSigma(T), sigma, 1e-9);
    const double h = 1e-6;
    const double fd =
      (HermiteOptimizer::sigmaToTime(sigma + h) - HermiteOptimizer::sigmaToTime(sigma - h)) /
      (2 * h);
    EXPECT_NEAR(d, fd, 1e-6);
  }
}

TEST(HermiteOptimizer, GradientMatchesFiniteDifference)
{
  std::mt19937 rng(3);
  const QuinticHermiteTraj traj = randomTraj(4, rng);

  /* tight limits so that every term is active somewhere */
  HermiteOptimizer::Params P;
  P.max_vel = 0.4;
  P.max_acc = 0.2;
  P.max_jerk = 0.3;
  P.w_jerk = 10.0;
  P.nonholonomic = true;
  P.max_yaw_rate = 0.05;
  P.max_pitch_rate = 0.05;
  P.min_vel = 0.55;
  P.dist0 = 1.5;
  P.w_guide = 2.0;

  HermiteOptimizer opt(P);
  opt.setDistanceFunction(sphereDistance(Eigen::Vector3d(2.0, 0.8, 1.2), 0.5));
  std::vector<Eigen::Vector3d> guide;
  for (int i = 1; i < traj.segmentNum(); ++i) {
    guide.push_back(traj.knots()[i].p + Eigen::Vector3d(0.1, -0.2, 0.05));
  }
  opt.setGuidePoints(guide);

  std::vector<double> x = opt.setProblem(traj);
  ASSERT_EQ(static_cast<int>(x.size()), opt.variableNum());

  std::vector<double> grad(x.size());
  HermiteOptimizer::CostTerms terms;
  const double f = opt.cost(x.data(), grad.data(), &terms);
  ASSERT_TRUE(std::isfinite(f));
  EXPECT_GT(terms.dist, 0.0);
  EXPECT_GT(terms.vel, 0.0);
  EXPECT_GT(terms.acc, 0.0);
  EXPECT_GT(terms.jerk, 0.0);
  EXPECT_GT(terms.yaw_rate, 0.0);
  EXPECT_GT(terms.pitch_rate, 0.0);
  EXPECT_GT(terms.min_vel, 0.0);

  double worst = 0.0;
  for (size_t n = 0; n < x.size(); ++n) {
    const double h = 1e-6 * std::max(1.0, std::fabs(x[n]));
    std::vector<double> xp = x, xm = x;
    xp[n] += h;
    xm[n] -= h;
    const double fd = (opt.cost(xp.data(), nullptr) - opt.cost(xm.data(), nullptr)) / (2 * h);
    const double err = std::fabs(fd - grad[n]) / std::max(1.0, std::fabs(fd));
    worst = std::max(worst, err);
    EXPECT_LT(err, 1e-4) << "variable " << n << ": analytic " << grad[n] << ", numeric " << fd;
  }
  std::printf("[gradient] %zu variables, worst relative error %.2e\n", x.size(), worst);
}

/* A detour around a sphere, with the nonholonomic limits of the robot. */
TEST(HermiteOptimizer, DetoursAroundObstacleWithinLimits)
{
  HermiteOptimizer::Params P;
  P.nonholonomic = true;
  P.min_vel = 0.1;
  P.max_iterations = 0;  // run to convergence
  P.max_time = 2.0;

  const auto dist = sphereDistance(Eigen::Vector3d(4.0, 0.3, 1.0), 0.8);
  HermiteOptimizer opt(P);
  opt.setDistanceFunction(dist);

  HermiteKnot start, end;
  start.p = Eigen::Vector3d(0.0, 0.0, 1.0);
  start.v = Eigen::Vector3d(0.3, 0.0, 0.0);
  end.p = Eigen::Vector3d(8.0, 0.0, 1.0);
  end.v = Eigen::Vector3d(0.3, 0.0, 0.0);
  const std::vector<Eigen::Vector3d> path = {
    start.p, {2.0, -0.6, 1.0}, {4.0, -0.9, 1.0}, {6.0, -0.6, 1.0}, end.p};

  std::vector<Eigen::Vector3d> guide;
  const QuinticHermiteTraj init = HermiteOptimizer::initialGuess(
    path, start, end, P.seg_length, P.init_speed_ratio * P.max_vel, &guide);
  opt.setGuidePoints(guide);

  QuinticHermiteTraj result;
  ASSERT_TRUE(opt.optimize(init, result));
  const HermiteOptimizer::Report & r = opt.report();

  const Profile prof = profile(result, dist);
  std::printf(
    "[detour] %d segments, %d iterations, %d evaluations, %.1f ms, cost %.3f -> %.3f\n",
    result.segmentNum(), r.iterations, r.evaluations, 1e3 * r.solve_time, r.initial_cost,
    r.final_cost);
  std::printf(
    "[detour] duration %.2f -> %.2f s, max speed %.3f, max acc %.3f, max yaw rate %.3f, "
    "min speed %.3f, min clearance %.3f\n",
    init.totalTime(), result.totalTime(), prof.max_speed, prof.max_acc, prof.max_yaw_rate,
    prof.min_speed, prof.min_clearance);

  EXPECT_LT(r.final_cost, r.initial_cost);

  /* boundary states are held exactly */
  EXPECT_LT((result.startState().p - start.p).norm(), 1e-12);
  EXPECT_LT((result.startState().v - start.v).norm(), 1e-12);
  EXPECT_LT((result.endState().p - end.p).norm(), 1e-12);
  EXPECT_LT((result.endState().v - end.v).norm(), 1e-12);
  EXPECT_LT((result.velocity(result.totalTime()) - end.v).norm(), 1e-9);

  /* soft constraints, so allow a small overshoot */
  EXPECT_GT(prof.min_clearance, 0.2);
  EXPECT_LT(prof.max_speed, 1.03 * P.max_vel);
  EXPECT_LT(prof.max_acc, 1.05 * P.max_acc);
  EXPECT_LT(prof.max_yaw_rate, 1.05 * P.max_yaw_rate);
  EXPECT_GT(prof.min_speed, 0.95 * P.min_vel);
}

/* The duration is a decision variable: a guess that is far too fast and one
 * that is far too slow settle on about the same timing. */
TEST(HermiteOptimizer, TimeIsOptimizedJointly)
{
  HermiteOptimizer::Params P;
  P.nonholonomic = true;
  P.min_vel = 0.1;
  P.max_iterations = 0;
  P.max_time = 2.0;

  HermiteKnot start, end;
  start.p = Eigen::Vector3d(0.0, 0.0, 1.0);
  start.v = Eigen::Vector3d(0.3, 0.0, 0.0);
  end.p = Eigen::Vector3d(6.0, 1.0, 1.0);
  end.v = Eigen::Vector3d(0.3, 0.0, 0.0);
  const std::vector<Eigen::Vector3d> path = {start.p, end.p};

  double durations[2];
  const double guesses[2] = {2.5 * P.max_vel, 0.25 * P.max_vel};
  for (int g = 0; g < 2; ++g) {
    HermiteOptimizer opt(P);
    const QuinticHermiteTraj init =
      HermiteOptimizer::initialGuess(path, start, end, P.seg_length, guesses[g]);
    QuinticHermiteTraj result;
    ASSERT_TRUE(opt.optimize(init, result));
    const Profile prof = profile(result, nullptr);
    std::printf(
      "[timing] guess %.2f m/s: duration %.2f -> %.2f s, max speed %.3f, max yaw rate %.3f, "
      "%d iterations, %.1f ms\n",
      guesses[g], init.totalTime(), result.totalTime(), prof.max_speed, prof.max_yaw_rate,
      opt.report().iterations, 1e3 * opt.report().solve_time);
    EXPECT_LT(prof.max_speed, 1.03 * P.max_vel);
    EXPECT_LT(prof.max_yaw_rate, 1.05 * P.max_yaw_rate);
    durations[g] = result.totalTime();
  }
  EXPECT_NEAR(durations[0], durations[1], 0.05 * durations[1]);
}

/* Random forests on a voxelized distance field, with guide paths pushed out of
 * the obstacles, solved under the production time budget. An early stop of the
 * line search shows up as a failure status with few iterations and a large
 * penalty residual. */
TEST(HermiteOptimizer, VoxelForestScenarios)
{
  struct Scenario
  {
    std::vector<Eigen::Vector3d> cyl, path;
    HermiteKnot start, end;
  };
  std::vector<Scenario> scenarios;

  std::mt19937 rng(42);
  std::uniform_real_distribution<double> ux(1.5, 5.5), uy(-1.5, 1.5), ur(0.3, 0.8);
  while (scenarios.size() < 40) {
    Scenario sc;
    for (int k = 0; k < 4; ++k) sc.cyl.emplace_back(ux(rng), uy(rng), ur(rng));
    sc.start.p = Eigen::Vector3d(0.0, 0.0, 1.0);
    sc.start.v = Eigen::Vector3d(0.3, 0.0, 0.0);
    sc.end.p = Eigen::Vector3d(7.0, 0.0, 1.0);
    sc.end.v = Eigen::Vector3d(0.3, 0.0, 0.0);
    if (std::any_of(sc.cyl.begin(), sc.cyl.end(), [&](const Eigen::Vector3d & c) {
          return std::hypot(c.x() - sc.start.p.x(), c.y()) < c.z() + 0.6 ||
                 std::hypot(c.x() - sc.end.p.x(), c.y()) < c.z() + 0.6;
        })) {
      continue;
    }
    /* straight line pushed radially out of every inflated cylinder */
    for (int i = 0; i <= 28; ++i) {
      Eigen::Vector3d p = sc.start.p + (sc.end.p - sc.start.p) * (i / 28.0);
      for (int pass = 0; pass < 3; ++pass) {
        for (const Eigen::Vector3d & c : sc.cyl) {
          Eigen::Vector2d r(p.x() - c.x(), p.y() - c.y());
          const double need = c.z() + 0.5;
          if (r.norm() < need) {
            if (r.norm() < 1e-6) r = Eigen::Vector2d(0.0, 1.0);
            r = r.normalized() * need;
            p.x() = c.x() + r.x();
            p.y() = c.y() + r.y();
          }
        }
      }
      sc.path.push_back(p);
    }
    /* keep only scenarios whose guide polyline itself clears every cylinder by
     * 0.35 m, sampled every 2 cm: the generator can wall a gap off */
    double guide_clear = 1e9;
    for (size_t i = 0; i + 1 < sc.path.size(); ++i) {
      for (int k = 0; k <= 20; ++k) {
        const Eigen::Vector3d q = sc.path[i] + (sc.path[i + 1] - sc.path[i]) * (k / 20.0);
        for (const Eigen::Vector3d & c : sc.cyl) {
          guide_clear = std::min(guide_clear, std::hypot(q.x() - c.x(), q.y() - c.y()) - c.z());
        }
      }
    }
    if (guide_clear < 0.35) continue;
    scenarios.push_back(sc);
  }

  struct Config
  {
    const char * name;
    int line_search;
    int restarts;
    bool check;  // assert on this one; the others are printed for comparison
  };
  const Config configs[] = {
    {"default (armijo+restart)", HermiteOptimizer::Params().line_search,
     HermiteOptimizer::Params().max_restarts, true},
    {"more-thuente, no restart", 0, 0, false},
  };

  for (const Config & cfg : configs) {
    HermiteOptimizer::Params P;
    P.nonholonomic = true;
    P.min_vel = 0.1;
    P.line_search = cfg.line_search;
    P.max_restarts = cfg.restarts;

    std::vector<double> residual, clearance, ms, iters;
    std::map<std::string, std::vector<double>> by_term;
    int stalled = 0;
    for (const Scenario & sc : scenarios) {
      HermiteOptimizer opt(P);
      const auto dist = voxelForest(sc.cyl, 0.1);
      opt.setDistanceFunction(dist);
      std::vector<Eigen::Vector3d> guide;
      const QuinticHermiteTraj init = HermiteOptimizer::initialGuess(
        sc.path, sc.start, sc.end, P.seg_length, P.init_speed_ratio * P.max_vel, &guide);
      opt.setGuidePoints(guide);
      QuinticHermiteTraj result;
      ASSERT_TRUE(opt.optimize(init, result));
      const HermiteOptimizer::Report & r = opt.report();
      const HermiteOptimizer::CostTerms & t = r.terms;
      residual.push_back(t.dist + t.vel + t.acc + t.jerk + t.yaw_rate + t.pitch_rate + t.min_vel);
      clearance.push_back(profile(result, dist).min_clearance);
      by_term["dist"].push_back(t.dist);
      by_term["vel"].push_back(t.vel);
      by_term["acc"].push_back(t.acc);
      by_term["yaw"].push_back(t.yaw_rate);
      by_term["pitch"].push_back(t.pitch_rate);
      by_term["minv"].push_back(t.min_vel);
      ms.push_back(1e3 * r.solve_time);
      iters.push_back(r.iterations);
      if (r.solver_status < 0 && r.solver_status != -997 && r.solver_status != -1021) ++stalled;
    }
    const auto med = [](std::vector<double> v) {
      std::sort(v.begin(), v.end());
      return v[v.size() / 2];
    };
    const auto p90 = [](std::vector<double> v) {
      std::sort(v.begin(), v.end());
      return v[v.size() * 9 / 10];
    };
    const int bad =
      std::count_if(clearance.begin(), clearance.end(), [](double c) { return c < 0.15; });
    std::printf(
      "[voxel] %-26s stalled %2d/%zu  residual med %7.3f p90 %8.3f  clearance<0.15 %2d  "
      "iters med %5.0f  time med %5.1f p90 %5.1f ms\n",
      cfg.name, stalled, scenarios.size(), med(residual), p90(residual), bad, med(iters), med(ms),
      p90(ms));
    std::printf("[voxel]   p90 by term:");
    for (const auto & [name, v] : by_term) std::printf(" %s %.2f", name.c_str(), p90(v));
    std::printf("\n");

    if (cfg.check) {
      EXPECT_EQ(stalled, 0);
      EXPECT_EQ(bad, 0);
      EXPECT_LT(p90(residual), 0.5);
    }
  }
}

}  // namespace
}  // namespace amphix
