#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace amphix
{

/// The units of the robot, one behind the other, and the joints between them. The names are those
/// of the URDF and of sensor_msgs/JointState.
struct RobotLayout
{
  std::vector<std::string> joint_names;  ///< yaw, pitch of each joint, from the head to the tail
  std::vector<std::string> screw_names;  ///< left, right of each unit, from the head to the tail

  std::size_t numJoints() const { return joint_names.size() / 2; }
  std::size_t numUnits() const { return screw_names.size() / 2; }

  bool operator==(const RobotLayout & other) const
  {
    return joint_names == other.joint_names && screw_names == other.screw_names;
  }
  bool operator!=(const RobotLayout & other) const { return !(*this == other); }
};

/// The order follows from how the links are connected, not from the names or the order in the file:
/// - The revolute joints form one chain, a yaw and a pitch axis in turn for each joint.
/// - Each unit has two continuous joints, the screws. One has "left" in its name, one "right".
/// Other joints, such as fixed ones, are ignored. Throws std::invalid_argument if the URDF cannot
/// be read or does not describe such a robot.
RobotLayout robotLayoutFromUrdf(const std::string & urdf);

}  // namespace amphix
