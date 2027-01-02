#include "asr_sdm_robot_layout/robot_layout.hpp"
#include "urdf.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

using amphix::RobotLayout;
using amphix::robotLayoutFromUrdf;
using Names = std::vector<std::string>;

TEST(RobotLayout, OrdersJointsAndScrewsFromHeadToTail)
{
  const RobotLayout layout = robotLayoutFromUrdf(robotUrdf(3));
  EXPECT_EQ(layout.numUnits(), 3u);
  EXPECT_EQ(layout.numJoints(), 2u);
  EXPECT_EQ(layout.joint_names, (Names{"yaw__0", "pitch__0", "yaw__1", "pitch__1"}));
  EXPECT_EQ(
    layout.screw_names, (Names{"rotor_left__0", "rotor_right__0", "rotor_left__1", "rotor_right__1",
      "rotor_left__2", "rotor_right__2"}));
}

// From 10 units on the order of the names is not that of the units.
TEST(RobotLayout, TakesAnyNumberOfUnits)
{
  for (int units : {1, 2, 4, 12}) {
    const RobotLayout layout = robotLayoutFromUrdf(robotUrdf(units));
    ASSERT_EQ(layout.numUnits(), static_cast<std::size_t>(units));
    ASSERT_EQ(layout.numJoints(), static_cast<std::size_t>(units - 1));
    for (int i = 0; i + 1 < units; ++i) {
      EXPECT_EQ(layout.joint_names[2 * i], "yaw__" + std::to_string(i));
      EXPECT_EQ(layout.screw_names[2 * i + 1], "rotor_right__" + std::to_string(i));
    }
  }
}

TEST(RobotLayout, RejectsOtherRobots)
{
  const std::string tail = "screwdrive_segment_1";
  EXPECT_THROW(robotLayoutFromUrdf(""), std::invalid_argument);
  EXPECT_THROW(robotLayoutFromUrdf("no xml"), std::invalid_argument);
  // No units, a yaw axis without a pitch axis, a joint beside the chain.
  EXPECT_THROW(
    robotLayoutFromUrdf("<robot name='r'><link name='base'/></robot>"), std::invalid_argument);
  EXPECT_THROW(
    robotLayoutFromUrdf(robotUrdf(2, joint("arm", "revolute", tail, "arm_link"))),
    std::invalid_argument);
  EXPECT_THROW(
    robotLayoutFromUrdf(robotUrdf(2, joint("arm", "revolute", "base", "arm_link"))),
    std::invalid_argument);
  // A third screw, one that is on neither side, one between the two axes of a joint.
  EXPECT_THROW(
    robotLayoutFromUrdf(robotUrdf(2, joint("other_left", "continuous", tail, "x"))),
    std::invalid_argument);
  EXPECT_THROW(
    robotLayoutFromUrdf(robotUrdf(2, joint("wheel", "continuous", tail, "x"))),
    std::invalid_argument);
  EXPECT_THROW(
    robotLayoutFromUrdf(robotUrdf(2, joint("left", "continuous", "joint_unit_cross_0", "x"))),
    std::invalid_argument);
}
