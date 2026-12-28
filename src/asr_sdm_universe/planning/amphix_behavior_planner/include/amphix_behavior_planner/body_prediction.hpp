#pragma once

/// The body along a reference path, from the joint angles.

#include <asr_sdm_body_model/body_model.hpp>

#include <memory>

#include "amphix_behavior_planner/reference_path.hpp"

namespace amphix::behavior_planner
{

using PredictedBodyConstPtr = std::shared_ptr<const body_model::PredictedBody>;

/// The robot at one moment: how far off the path, which way it points, and how it is bent.
struct BodyPose
{
  Vec3 offset = Vec3::Zero();   ///< [m] from the point of the path beside the head to the head
  Vec3 heading = Vec3::Zero();  ///< body axis of the head; zero: along the path
  body_model::JointAngles angles;
};

/// The shapes of the body while the head drives along `path`, from arc length `start` on. There the
/// robot is at `pose`; it gets onto the path within half a metre.
PredictedBodyConstPtr predictBody(
  const body_model::BodyModel & model, const ReferencePath & path, double start,
  const BodyPose & pose);

}  // namespace amphix::behavior_planner
