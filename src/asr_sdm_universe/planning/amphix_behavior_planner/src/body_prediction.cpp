#include "amphix_behavior_planner/body_prediction.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace amphix::behavior_planner
{

PredictedBodyConstPtr predictBody(
  const body_model::BodyModel & model, const ReferencePath & path, double start,
  const BodyPose & pose)
{
  constexpr double kSpacing = 0.05;   // [m] between the shapes
  constexpr double kAhead = 10.0;     // [m] the robot does not get further within the simulations
  constexpr double kPastEnd = 0.5;    // [m]
  constexpr double kOntoPath = 0.5;   // [m]
  const double length = std::clamp(path.length() + kPastEnd - start, kSpacing, kAhead);
  std::vector<Vec3> way;
  for (int k = 0; k * kSpacing <= length + 1e-9; ++k) {
    const double ahead = k * kSpacing;
    way.push_back(
      path.positionAt(start + ahead) + std::max(1.0 - ahead / kOntoPath, 0.0) * pose.offset);
  }
  return std::make_shared<body_model::PredictedBody>(
    model.predict(way, start, kSpacing, pose.heading, pose.angles));
}

}  // namespace amphix::behavior_planner
