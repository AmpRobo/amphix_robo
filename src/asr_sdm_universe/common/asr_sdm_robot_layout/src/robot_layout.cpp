#include "asr_sdm_robot_layout/robot_layout.hpp"

#include <urdf_model/joint.h>
#include <urdf_model/link.h>
#include <urdf_model/model.h>
#include <urdf_parser/urdf_parser.h>

#include <map>
#include <stdexcept>

namespace amphix
{

namespace
{

struct Joints
{
  /// By the number of revolute joints between them and the root.
  std::multimap<std::size_t, std::string> axes;
  std::multimap<std::size_t, std::string> screws;
};

void collect(const urdf::Link & link, std::size_t depth, Joints & joints)
{
  for (const auto & joint : link.child_joints) {
    std::size_t child_depth = depth;
    if (joint->type == urdf::Joint::REVOLUTE) {
      joints.axes.emplace(depth, joint->name);
      ++child_depth;
    } else if (joint->type == urdf::Joint::CONTINUOUS) {
      joints.screws.emplace(depth, joint->name);
    }
    for (const auto & child : link.child_links) {
      if (child->name == joint->child_link_name) {
        collect(*child, child_depth, joints);
      }
    }
  }
}

bool contains(const std::string & text, const char * part)
{
  return text.find(part) != std::string::npos;
}

}  // namespace

RobotLayout robotLayoutFromUrdf(const std::string & urdf)
{
  const urdf::ModelInterfaceSharedPtr model = urdf::parseURDF(urdf);
  if (!model || !model->getRoot()) {
    throw std::invalid_argument("the robot description is not a valid URDF");
  }
  Joints joints;
  collect(*model->getRoot(), 0, joints);

  RobotLayout layout;
  for (const auto & [depth, name] : joints.axes) {
    if (depth != layout.joint_names.size()) {
      throw std::invalid_argument("the revolute joint " + name + " is beside the chain of units");
    }
    layout.joint_names.push_back(name);
  }
  if (layout.joint_names.size() % 2 != 0) {
    throw std::invalid_argument(
            "there are " + std::to_string(layout.joint_names.size()) +
            " revolute joints, but each joint of the robot has two, yaw and pitch");
  }

  layout.screw_names.resize(2 * (layout.numJoints() + 1));
  for (const auto & [depth, name] : joints.screws) {
    const bool left = contains(name, "left");
    if (depth % 2 != 0 || left == contains(name, "right")) {
      throw std::invalid_argument(
              "the continuous joint " + name + " is not the left or right screw of a unit");
    }
    std::string & screw = layout.screw_names[depth + (left ? 0 : 1)];
    if (!screw.empty()) {
      throw std::invalid_argument("the screws " + screw + " and " + name + " are on the same side");
    }
    screw = name;
  }
  for (std::size_t i = 0; i < layout.screw_names.size(); ++i) {
    if (layout.screw_names[i].empty()) {
      throw std::invalid_argument(
              "unit " + std::to_string(i / 2) + " has no " + (i % 2 == 0 ? "left" : "right") +
              " screw");
    }
  }
  return layout;
}

}  // namespace amphix
