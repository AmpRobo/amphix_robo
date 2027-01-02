#pragma once

#include <string>

/// A joint and the link it moves.
inline std::string joint(
  const std::string & name, const std::string & type, const std::string & parent,
  const std::string & child)
{
  return "<joint name='" + name + "' type='" + type + "'><parent link='" + parent +
         "'/><child link='" + child +
         "'/><axis xyz='0 0 1'/><limit effort='1' velocity='1' lower='-1' upper='1'/></joint>"
         "<link name='" + child + "'/>";
}

/// The robot of asr_sdm.urdf.xacro without its shapes. Written from the tail to the head, so that
/// the order in the file is of no help.
inline std::string robotUrdf(int units, const std::string & extra = "")
{
  std::string urdf;
  for (int i = units - 1; i >= 0; --i) {
    const std::string n = std::to_string(i);
    const std::string unit = "screwdrive_segment_" + n;
    urdf += joint("rotor_right__" + n, "continuous", unit, "rotor_right_" + n);
    urdf += joint("rotor_left__" + n, "continuous", unit, "rotor_left_" + n);
    if (i + 1 < units) {
      urdf += joint(
        "connect_" + n, "fixed", "joint_unit_b_" + n, "screwdrive_segment_" + std::to_string(i + 1));
      urdf += joint("pitch__" + n, "revolute", "joint_unit_cross_" + n, "joint_unit_b_" + n);
      urdf += joint("yaw__" + n, "revolute", "joint_unit_a_" + n, "joint_unit_cross_" + n);
      urdf += joint("mount_" + n, "fixed", unit, "joint_unit_a_" + n);
    }
  }
  return "<robot name='r'><link name='base'/>" + extra + urdf +
         joint("base_joint", "fixed", "base", "screwdrive_segment_0") + "</robot>";
}
