/**
* This file is part of Fast-Planner.
*
* Copyright 2019 Boyu Zhou, Aerial Robotics Group, Hong Kong University of Science and Technology, <uav.ust.hk>
* Developed by Boyu Zhou <bzhouai at connect dot ust dot hk>, <uv dot boyuzhou at gmail dot com>
* for more information see <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* Fast-Planner is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* Fast-Planner is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with Fast-Planner. If not, see <http://www.gnu.org/licenses/>.
*/



#ifndef _NON_UNIFORM_BSPLINE_H_
#define _NON_UNIFORM_BSPLINE_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <functional>
#include <iostream>

using namespace std;

namespace fast_planner {
// An implementation of non-uniform B-spline with different dimensions
// It also represents uniform B-spline which is a special case of non-uniform
class NonUniformBspline {
private:
  // control points for B-spline with different dimensions.
  // Each row represents one single control point
  // The dimension is determined by column number
  // e.g. B-spline with N points in 3D space -> Nx3 matrix
  Eigen::MatrixXd control_points_;

  int             p_, n_, m_;  // p degree, n+1 control points, m = n+p+1
  Eigen::VectorXd u_;          // knots vector
  double          interval_;   // knot span \delta t

  Eigen::MatrixXd getDerivativeControlPoints();

  double limit_vel_, limit_acc_, limit_ratio_;  // physical limits and time adjustment ratio

public:
  // Largest speed allowed at a position, for the spatial reallocateTime().
  using SpeedLimit = std::function<double(const Eigen::VectorXd&)>;
  // Shortest time allowed between two consecutive velocity control points,
  // given their directions, for resetTime().
  using TurnTime = std::function<double(const Eigen::VectorXd&, const Eigen::VectorXd&)>;

private:
  // Smallest speed_limit on the curve over the knots [u_(first), u_(last)].
  double minSpeedLimit(int first, int last, const SpeedLimit& speed_limit);

public:
  NonUniformBspline() {}
  NonUniformBspline(const Eigen::MatrixXd& points, const int& order, const double& interval);
  ~NonUniformBspline();

  // initialize as an uniform B-spline
  void setUniformBspline(const Eigen::MatrixXd& points, const int& order, const double& interval);

  // get / set basic bspline info

  void                                   setKnot(const Eigen::VectorXd& knot);
  Eigen::VectorXd                        getKnot();
  Eigen::MatrixXd                        getControlPoint();
  double                                 getInterval();
  void                                   getTimeSpan(double& um, double& um_p);
  pair<Eigen::VectorXd, Eigen::VectorXd> getHeadTailPts();

  // compute position / derivative

  Eigen::VectorXd   evaluateDeBoor(const double& u);   // use u \in [up, u_mp]
  Eigen::VectorXd   evaluateDeBoorT(const double& t);  // use t \in [0, duration]
  NonUniformBspline getDerivative();

  // 3D B-spline interpolation of points in point_set, with boundary vel&acc
  // constraints
  // input : (K+2) points with boundary vel/acc; ts
  // output: (K+6) control_pts
  static void parameterizeToBspline(const double& ts, const vector<Eigen::Vector3d>& point_set,
                                    const vector<Eigen::Vector3d>& start_end_derivative,
                                    Eigen::MatrixXd&               ctrl_pts);

  /* check feasibility, adjust time */

  void   setPhysicalLimits(const double& vel, const double& acc);
  bool   checkFeasibility(bool show = false);
  double checkRatio();
  void   lengthenTime(const double& ratio);
  bool   reallocateTime(bool show = false);
  // reallocateTime() against a speed bound that varies along the path. A
  // velocity control point is too fast when an axis exceeds limit_vel_ or its
  // norm exceeds speed_limit anywhere on the part of the curve it shapes; its
  // knot span is then stretched by at most limit_ratio_ per call. An empty
  // speed_limit leaves the global limit only. keep_boundary leaves the knot
  // spans that fix position, velocity and acceleration at both ends alone, so
  // the curve still starts and ends in the same state; violations inside those
  // spans are not repaired. Returns true when nothing was too fast.
  bool   reallocateTime(const SpeedLimit& speed_limit, bool keep_boundary, bool show = false);
  // Re-derives the knot spacing from scratch instead of stretching the current
  // one: every knot interval the boundary states do not depend on is set to
  // the shortest length that keeps the speed of each velocity control point
  // within limit_vel_ and within speed_limit along the curve it shapes,
  // and that gives each pair of consecutive velocity control points at least
  // turn_time to turn. Spans may shrink as well as grow. The first 2p-1 and
  // last 2p-1 intervals keep their length, so the start and end states do not
  // change. Acceleration is not looked at; run reallocateTime() afterwards.
  // Empty callbacks drop their bound.
  void   resetTime(const SpeedLimit& speed_limit, const TurnTime& turn_time);

  /* for performance evaluation */

  double getTimeSum();
  double getLength(const double& res = 0.01);
  double getJerk();
  void   getMeanAndMaxVel(double& mean_v, double& max_v);
  void   getMeanAndMaxAcc(double& mean_a, double& max_a);

  void recomputeInit();

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace fast_planner
#endif