#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "amphix_forge_bridge/protocol.hpp"

namespace afb = amphix::forge_bridge;

namespace
{

const char * kUrdf = R"(<robot name="r">
  <link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="fixed_j" type="fixed"><parent link="a"/><child link="b"/></joint>
  <joint name="rev" type="revolute"><parent link="a"/><child link="b"/>
    <limit lower="-1.5707963" upper="0.7853981" effort="1" velocity="1"/></joint>
  <joint name="screw" type="continuous"><parent link="b"/><child link="c"/></joint>
  <joint name="slide" type="prismatic"><parent link="c"/><child link="d"/>
    <limit lower="0" upper="0.05" effort="1" velocity="1"/></joint>
</robot>)";

}  // namespace

TEST(Protocol, EncodeDecodeRoundtripAndNonFinite)
{
  Json::Value m(Json::objectValue);
  m["a"] = 1;
  m["b"].append(1.5);
  m["b"].append(std::nan(""));
  m["c"]["d"] = INFINITY;
  m["name"] = "関節";
  const std::string text = afb::encode(m);
  EXPECT_EQ(text.find('\n'), std::string::npos);  // compact, single line
  EXPECT_NE(text.find("関節"), std::string::npos);

  const auto back = afb::decode(text);
  ASSERT_TRUE(back);
  EXPECT_EQ((*back)["a"].asInt(), 1);
  EXPECT_DOUBLE_EQ((*back)["b"][0].asDouble(), 1.5);
  EXPECT_TRUE((*back)["b"][1].isNull());
  EXPECT_TRUE((*back)["c"]["d"].isNull());

  EXPECT_FALSE(afb::decode("[1,2]"));
  EXPECT_FALSE(afb::decode("not json"));
  EXPECT_FALSE(afb::decode(""));
  EXPECT_FALSE(afb::decode("{\"a\":1} trailing"));
}

TEST(Protocol, TopicLevelsAndPrefixes)
{
  EXPECT_TRUE(afb::isTopicLevel("radxa-zero3_01.lab"));
  EXPECT_FALSE(afb::isTopicLevel(""));
  EXPECT_FALSE(afb::isTopicLevel("a/b"));
  EXPECT_FALSE(afb::isTopicLevel("+"));
  EXPECT_FALSE(afb::isTopicLevel(std::string(65, 'a')));
  EXPECT_EQ(afb::sanitizeTopicLevel("my robot#1"), "my-robot-1");
  EXPECT_EQ(afb::sanitizeTopicLevel(""), "robot");
  EXPECT_TRUE(afb::isValidPrefix("amphix/v1"));
  EXPECT_FALSE(afb::isValidPrefix("amphix//v1"));
  EXPECT_FALSE(afb::isValidPrefix("amphix/#"));
  EXPECT_FALSE(afb::isValidPrefix(""));

  const auto t = afb::robotTopics("amphix/v1", "snake");
  EXPECT_EQ(t.info, "amphix/v1/robots/snake/info");
  EXPECT_EQ(t.telemetry, "amphix/v1/robots/snake/telemetry");
  EXPECT_EQ(t.result_prefix, "amphix/v1/robots/snake/result/");
}

TEST(Protocol, ParseBrokerUrl)
{
  auto a = afb::parseBrokerUrl("mqtt://localhost:1883");
  ASSERT_TRUE(a);
  EXPECT_FALSE(a->tls);
  EXPECT_EQ(a->host, "localhost");
  EXPECT_EQ(a->port, 1883);

  a = afb::parseBrokerUrl("mqtts://broker.example.com");
  ASSERT_TRUE(a);
  EXPECT_TRUE(a->tls);
  EXPECT_EQ(a->port, 8883);
  EXPECT_EQ(afb::formatBrokerUrl(*a), "mqtts://broker.example.com:8883");

  a = afb::parseBrokerUrl("192.168.1.5:1884");
  ASSERT_TRUE(a);
  EXPECT_EQ(a->host, "192.168.1.5");
  EXPECT_EQ(a->port, 1884);

  a = afb::parseBrokerUrl("ssl://[fd00::5]:8884/");
  ASSERT_TRUE(a);
  EXPECT_TRUE(a->tls);
  EXPECT_EQ(a->host, "fd00::5");
  EXPECT_EQ(afb::formatBrokerUrl(*a), "mqtts://[fd00::5]:8884");

  EXPECT_FALSE(afb::parseBrokerUrl("ws://broker/mqtt"));
  EXPECT_FALSE(afb::parseBrokerUrl("mqtt://user:pw@host"));
  EXPECT_FALSE(afb::parseBrokerUrl("mqtt://host:99999"));
  EXPECT_FALSE(afb::parseBrokerUrl("mqtt://:1883"));

  EXPECT_TRUE(afb::isLocalHost("localhost"));
  EXPECT_TRUE(afb::isLocalHost("127.0.0.1"));
  EXPECT_FALSE(afb::isLocalHost("192.168.1.5"));
}

TEST(Protocol, Discovery)
{
  EXPECT_TRUE(afb::isDiscover("{\"amphix\":\"discover\",\"v\":2}\n"));
  EXPECT_FALSE(afb::isDiscover("{\"amphix\":\"announce\"}"));
  EXPECT_FALSE(afb::isDiscover("hello"));

  afb::AnnounceInfo info;
  info.robot_id = "snake";
  info.broker_port = 1884;
  const auto a = afb::announce(info);
  EXPECT_EQ(a["amphix"].asString(), "announce");
  EXPECT_EQ(a["v"].asInt(), 2);
  EXPECT_EQ(a["broker_url"].asString(), "");
  EXPECT_EQ(a["broker_port"].asInt(), 1884);
  EXPECT_EQ(a["topic_prefix"].asString(), "amphix/v1");
}

TEST(Protocol, ParseCommand)
{
  const auto t = afb::robotTopics("amphix/v1", "snake");
  const auto ok = afb::parseCommand(
    R"({"id":"7","reply_to":"amphix/v1/robots/snake/result/forge-1","command":{"type":"home"}})", t);
  ASSERT_TRUE(ok);
  EXPECT_EQ(ok->id.asString(), "7");
  EXPECT_EQ(ok->type, "home");

  // reply_to must be one of this robot's result topics, one level deep.
  EXPECT_FALSE(afb::parseCommand(
    R"({"id":1,"reply_to":"amphix/v1/robots/other/result/x","command":{"type":"home"}})", t));
  EXPECT_FALSE(afb::parseCommand(
    R"({"id":1,"reply_to":"amphix/v1/robots/snake/result/a/b","command":{"type":"home"}})", t));
  EXPECT_FALSE(afb::parseCommand(
    R"({"id":1,"reply_to":"amphix/v1/robots/snake/result/","command":{"type":"home"}})", t));
  EXPECT_FALSE(afb::parseCommand(R"({"id":1,"reply_to":"amphix/v1/robots/snake/result/x"})", t));
  EXPECT_FALSE(afb::parseCommand("garbage", t));
}

TEST(Protocol, StateMessages)
{
  afb::StateSnapshot a;
  a.battery = 80.0;
  afb::StateSnapshot b = a;
  b.battery = 80.4;
  EXPECT_FALSE(afb::stateChanged(a, b));
  b.battery = 79.0;
  EXPECT_TRUE(afb::stateChanged(a, b));
  b = a;
  b.mode = "estop";
  EXPECT_TRUE(afb::stateChanged(a, b));
  b = a;
  b.temperature = 40.0;
  EXPECT_TRUE(afb::stateChanged(a, b));

  const auto m = afb::stateMessage(a, 1234);
  EXPECT_EQ(m["mode"].asString(), "idle");
  EXPECT_DOUBLE_EQ(m["battery"].asDouble(), 80.0);
  EXPECT_TRUE(m["temperature"].isNull());
  EXPECT_EQ(m["t"].asInt64(), 1234);
  EXPECT_FALSE(afb::statusMessage(false, 0)["online"].asBool());
}

TEST(Protocol, ParseUrdfJoints)
{
  const auto joints = afb::parseUrdfJoints(kUrdf);
  EXPECT_EQ(joints.order, (std::vector<std::string>{"rev", "screw", "slide"}));
  ASSERT_NE(joints.find("rev"), nullptr);
  EXPECT_DOUBLE_EQ(joints.find("rev")->limits.first, -90.0);
  EXPECT_DOUBLE_EQ(joints.find("rev")->limits.second, 45.0);
  EXPECT_DOUBLE_EQ(joints.find("screw")->limits.first, afb::kDefaultLimitMin);
  EXPECT_DOUBLE_EQ(joints.find("slide")->limits.second, 50.0);
  EXPECT_EQ(joints.find("fixed_j"), nullptr);
  EXPECT_TRUE(afb::parseUrdfJoints("<not xml").empty());
}

TEST(Protocol, ToDisplay)
{
  const auto joints = afb::parseUrdfJoints(kUrdf);
  EXPECT_NEAR(afb::toDisplay(M_PI / 2, joints.find("rev")), 90.0, 1e-9);
  EXPECT_NEAR(afb::toDisplay(3 * M_PI, joints.find("screw")), -180.0, 1e-9);
  EXPECT_NEAR(afb::toDisplay(-M_PI / 2, joints.find("screw")), -90.0, 1e-9);
  EXPECT_NEAR(afb::toDisplay(0.01, joints.find("slide")), 10.0, 1e-9);
  EXPECT_NEAR(afb::toDisplay(1.0, nullptr), 57.29577951, 1e-6);
  EXPECT_TRUE(std::isnan(afb::toDisplay(std::nan(""), nullptr)));
}

TEST(Protocol, SelectJointsAndDescriptor)
{
  const auto urdf = afb::parseUrdfJoints(kUrdf);
  using V = std::vector<std::string>;
  EXPECT_EQ(afb::selectJoints({"slide"}, {"rev"}, urdf), V{"slide"});
  EXPECT_EQ(afb::selectJoints({}, {"screw", "rev"}, urdf), (V{"screw", "rev"}));
  EXPECT_EQ(afb::selectJoints({}, {}, urdf), (V{"rev", "screw", "slide"}));

  afb::DescriptorInfo info;
  info.robot_id = "x";
  info.temperature_label = "CPU temp";
  info.ros_distro = "jazzy";
  const auto d = afb::descriptor(info, {"rev", "unknown"}, urdf);
  EXPECT_EQ(d["joint_names"].size(), 2u);
  EXPECT_DOUBLE_EQ(d["joint_limits"][0][0].asDouble(), -90.0);
  EXPECT_DOUBLE_EQ(d["joint_limits"][1][1].asDouble(), 180.0);
  EXPECT_EQ(d["temperature_label"].asString(), "CPU temp");
  EXPECT_EQ(d["ros_distro"].asString(), "jazzy");
  EXPECT_EQ(d["v"].asInt(), afb::kProtocolVersion);
}

TEST(Protocol, ApplyCommand)
{
  EXPECT_EQ(afb::applyCommand("idle", "run").mode, "running");
  EXPECT_EQ(afb::applyCommand("running", "estop").mode, "estop");
  EXPECT_EQ(afb::applyCommand("estop", "stop").mode, "estop");
  const auto refused = afb::applyCommand("estop", "run");
  EXPECT_EQ(refused.mode, "estop");
  EXPECT_TRUE(refused.error);
  EXPECT_EQ(afb::applyCommand("estop", "home").mode, "homing");
  EXPECT_FALSE(afb::applyCommand("estop", "home").error);
  EXPECT_TRUE(afb::applyCommand("idle", "fly").error);
}

TEST(Protocol, BatteryAndCpuTemperature)
{
  EXPECT_DOUBLE_EQ(*afb::batteryPercent(0.5), 50.0);
  EXPECT_DOUBLE_EQ(*afb::batteryPercent(1.5), 100.0);
  EXPECT_FALSE(afb::batteryPercent(std::nan("")));

  const auto dir = std::filesystem::temp_directory_path() /
                   ("afb_thermal_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()));
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "z0") << "45000\n";
  std::ofstream(dir / "z1") << "52500\n";
  std::ofstream(dir / "z2") << "garbage";
  const auto best = afb::readCpuTemperature((dir / "z*").string());
  ASSERT_TRUE(best);
  EXPECT_DOUBLE_EQ(*best, 52.5);
  EXPECT_FALSE(afb::readCpuTemperature((dir / "none*").string()));
  std::filesystem::remove_all(dir);
}
