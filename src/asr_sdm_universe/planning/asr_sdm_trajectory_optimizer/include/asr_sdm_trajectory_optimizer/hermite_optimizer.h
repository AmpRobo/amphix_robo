// Copyright (c) Amphibious Robotics.
// Joint space-time optimizer for quintic Hermite trajectories.

#ifndef _HERMITE_OPTIMIZER_H_
#define _HERMITE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>

#include <asr_sdm_trajectory_optimizer/quintic_hermite_traj.h>

#include <chrono>
#include <functional>
#include <memory>
#include <vector>

namespace amphix
{

/* Optimizes the interior knot states (position, velocity, acceleration) and
 * every segment duration of a QuinticHermiteTraj in a single L-BFGS solve, in
 * the manner of MIGHTY (Kondo et al., 2025). The start and end knot states are
 * held fixed, so the result leaves the current state of the robot and joins the
 * trajectory after the window with continuous position, velocity and
 * acceleration.
 *
 * Decision variables, per interior knot i: p_i, vhat_i = Tbar_i v_i and
 * ahat_i = Tbar_i^2 a_i, where Tbar_i is the mean duration of the two segments
 * meeting at the knot. Per segment s: sigma_s, with T_s = tau(sigma_s) a smooth
 * positive map. The scaling keeps the variables of similar magnitude whatever
 * the timing.
 *
 * Objective:
 *   w_time * sum T_s                                     (travel time)
 * + w_smooth * integral |jerk|^2                         (closed form)
 * + w_guide * sum |p_i - guide_i|^2                      (topological guide)
 * + sum over samples of the hinge penalties below, each normalized by its own
 *   limit so the weights are dimensionless:
 *     clearance  ((dist0 - d) / dist0)^2
 *     velocity   (|v|^2 / v_max^2 - 1)^2, likewise acceleration and jerk
 *     yaw rate   (|yaw_rate| / max_yaw_rate - 1)^2, likewise pitch rate
 *     min speed  (1 - |v| / min_vel)^2
 *
 * The penalties are summed over samples rather than integrated over time: an
 * integral would let the solver shrink a penalty by rushing through it. */
class HermiteOptimizer
{
public:
  struct Params
  {
    /* limits; a non-positive limit disables its term */
    double max_vel = 0.4;
    double max_acc = 0.4;
    double max_jerk = -1.0;
    bool nonholonomic = false;
    double max_yaw_rate = 0.2;
    double max_pitch_rate = 0.2;
    double min_vel = 0.0;
    double dist0 = 0.3;  // clearance hinge [m]

    /* weights */
    double w_time = 1.0;
    double w_smooth = 10.0;
    double w_guide = 0.5;
    double w_dist = 100.0;
    double w_vel = 100.0;
    double w_acc = 100.0;
    double w_jerk = 0.0;
    double w_yaw_rate = 100.0;
    double w_pitch_rate = 100.0;
    double w_min_vel = 10.0;

    int samples_per_seg = 16;

    /* solver budget; a non-positive value disables that bound */
    int max_iterations = 500;
    double max_time = 0.03;  // [s]

    /* L-BFGS line search, as lbfgs::LineSearch: 0 More-Thuente, 1 backtracking
     * Armijo, 2 backtracking weak Wolfe, 3 backtracking strong Wolfe. The ESDF
     * is trilinear, so its gradient jumps at voxel faces, and the map thread
     * may update it during a solve; More-Thuente gives up on both. */
    int line_search = 1;
    /* Restarts from the best iterate, with a fresh memory, after the line
     * search gives up. */
    int max_restarts = 5;
    /* Stops once the cost has fallen by less than stop_delta (relative) over
     * the last stop_past iterations. Replayed planner problems were no worse
     * with 3e-4 over 5 than with 1e-5 over 3, which ran most of them to the
     * iteration cap for a few percent of travel time. */
    double stop_delta = 3.0e-4;
    int stop_past = 5;

    /* initial guess */
    double seg_length = 1.0;        // knot spacing along the guide path [m]
    double init_speed_ratio = 0.7;  // initial speed as a fraction of max_vel

    /* Reads the hermite.* weights and the manager.* limits shared with the
     * B-spline optimizer. */
    static Params fromNode(const std::shared_ptr<rclcpp::Node> & nh);
  };

  /* Distance to the nearest obstacle at pos and its gradient. Returns false
   * where the map has no answer, which skips the sample. */
  using DistanceFn =
    std::function<bool(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad)>;

  struct CostTerms
  {
    double time = 0.0;
    double smooth = 0.0;
    double guide = 0.0;
    double dist = 0.0;
    double vel = 0.0;
    double acc = 0.0;
    double jerk = 0.0;
    double yaw_rate = 0.0;
    double pitch_rate = 0.0;
    double min_vel = 0.0;

    double total() const
    {
      return time + smooth + guide + dist + vel + acc + jerk + yaw_rate + pitch_rate + min_vel;
    }
  };

  struct Report
  {
    int iterations = 0;  // summed over restarts
    int evaluations = 0;
    int restarts = 0;
    double solve_time = 0.0;  // [s]
    double initial_cost = 0.0;
    double final_cost = 0.0;
    CostTerms terms;  // breakdown of the returned trajectory
    bool solver_ok = false;
    int solver_status = 0;  // lbfgs::Status
  };

  HermiteOptimizer() = default;
  explicit HermiteOptimizer(const Params & params) : params_(params) {}

  void setParams(const Params & params) { params_ = params; }
  const Params & params() const { return params_; }

  void setDistanceFunction(DistanceFn fn) { distance_fn_ = std::move(fn); }

  /* One target position per interior knot of the next problem; an empty set,
   * or one of the wrong size, disables the guide term. */
  void setGuidePoints(std::vector<Eigen::Vector3d> guide) { guide_pts_ = std::move(guide); }

  /* Optimizes init and writes the best trajectory found into result. The
   * start and end knot states of init are kept. Returns false only when init
   * is not a valid trajectory; running out of budget still returns the best
   * iterate. */
  bool optimize(const QuinticHermiteTraj & init, QuinticHermiteTraj & result);

  const Report & report() const { return report_; }

  /* Initial guess along a guide path. Knots are spread evenly by arc length,
   * roughly seg_length apart, with the given boundary states at either end.
   * Durations assume ref_speed; interior velocities are the Catmull-Rom
   * estimates and accelerations start at zero. When interior is not null it
   * receives the interior knot positions, ready for setGuidePoints. */
  static QuinticHermiteTraj initialGuess(
    const std::vector<Eigen::Vector3d> & path, const HermiteKnot & start, const HermiteKnot & end,
    double seg_length, double ref_speed, std::vector<Eigen::Vector3d> * interior = nullptr);

  /* --- problem-level access, exposed for gradient tests --- */

  /* Fixes the boundary states and segment count from traj and returns its
   * decision vector. */
  std::vector<double> setProblem(const QuinticHermiteTraj & traj);
  /* Cost at x; when grad is not null it receives the gradient. Requires
   * setProblem. */
  double cost(const double * x, double * grad, CostTerms * terms = nullptr);
  QuinticHermiteTraj decode(const double * x) const;
  int variableNum() const { return variable_num_; }

  /* Positive duration map T(sigma) and its derivative, C1 and quadratic for
   * large sigma so a long line-search step cannot overflow. */
  static double sigmaToTime(double sigma, double * dT_dsigma = nullptr);
  static double timeToSigma(double T);

private:
  /* Cost of the samples of one segment. Adds the gradient with respect to the
   * Bezier control points into grad_c and returns the explicit derivative with
   * respect to the duration (control points held fixed) in dT. */
  void sampleCost(
    int seg, const BezierPoints & c, double T, BezierPoints & grad_c, double & dT,
    CostTerms & terms);

  bool budgetExhausted(int iteration) const;

  Params params_;
  DistanceFn distance_fn_;
  std::vector<Eigen::Vector3d> guide_pts_;

  /* problem */
  int seg_num_ = 0;
  int variable_num_ = 0;
  HermiteKnot start_, end_;
  bool start_slow_ = false;  // boundary below min_vel: no min-speed penalty
  bool end_slow_ = false;    // on the adjoining segment

  /* evaluation buffers */
  std::vector<HermiteKnot> knots_;
  std::vector<double> T_, dT_dsigma_;
  std::vector<Eigen::Vector3d> gp_, gv_, ga_;
  std::vector<double> gT_;

  /* solve bookkeeping */
  std::vector<double> best_x_;
  double best_cost_ = 0.0;
  int evaluations_ = 0;
  std::chrono::steady_clock::time_point start_time_;
  Report report_;
};

}  // namespace amphix

#endif
