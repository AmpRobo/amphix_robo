/// ModelPublisher against a real mosquitto broker. Skipped when mosquitto is not installed.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "amphix_forge_bridge/model_publisher.hpp"
#include "mosquitto_broker.hpp"

namespace afb = amphix::forge_bridge;
namespace fs = std::filesystem;
using namespace std::chrono_literals;
using afb::test::Broker;
using afb::test::brokerConfig;
using afb::test::waitFor;

namespace
{

std::string urdf(const std::string & mesh)
{
  return "<robot name='r'><link name='base'><visual><geometry><mesh filename='package://bot/" +
         mesh + "'/></geometry></visual></link></robot>";
}

/// The bridge's side: a link and a publisher wired like bridge_node.cpp does it.
struct Bridge
{
  Bridge(int port, const afb::Topics & topics, const fs::path & root)
  : link(
      brokerConfig(port, "test-bridge"),
      [this](bool connected, const std::string &) {
        if (connected) {
          model->onConnected();
        }
      },
      [this](const std::string &, const std::string & payload, bool retained) {
        model->onManifest(payload, retained);
      })
  {
    model = std::make_unique<afb::ModelPublisher>(
      link, topics, "base_link",
      [root](const std::string & package) -> std::optional<std::string> {
        return (root / package).string();
      },
      [this](afb::LogLevel, const std::string & text) {
        std::lock_guard lock(mutex);
        logs.push_back(text);
      });
    model->start();
    link.start();
  }
  ~Bridge()
  {
    model->stop();
    link.stop();
  }

  bool logged(const std::string & text)
  {
    std::lock_guard lock(mutex);
    return std::any_of(logs.begin(), logs.end(), [&](const std::string & line) {
      return line.find(text) != std::string::npos;
    });
  }

  std::mutex mutex;
  std::vector<std::string> logs;
  afb::MqttLink link;
  std::unique_ptr<afb::ModelPublisher> model;
};

class ModelPublisherTest : public afb::test::BrokerTest
{
protected:
  void SetUp() override
  {
    BrokerTest::SetUp();
    root_ = fs::temp_directory_path() / ("afb_publisher_" + std::to_string(port_));
    fs::create_directories(root_ / "bot");
    // Random bytes do not compress: this one takes several parts.
    std::string noise(250000, '\0');
    std::mt19937 random(1);
    std::generate(noise.begin(), noise.end(), [&] { return static_cast<char>(random()); });
    std::ofstream(root_ / "bot/big.stl", std::ios::binary) << noise;
    std::ofstream(root_ / "bot/small.stl", std::ios::binary) << "small";
  }
  void TearDown() override { fs::remove_all(root_); }

  /// Every retained model message on the broker, by topic.
  std::map<std::string, std::string> retained()
  {
    std::mutex mutex;
    std::map<std::string, std::string> found;
    afb::MqttLink app(
      brokerConfig(port_, "test-app"), {},
      [&](const std::string & topic, const std::string & payload, bool is_retained) {
        std::lock_guard lock(mutex);
        if (is_retained) {
          found[topic] = payload;
        }
      });
    app.start();
    EXPECT_TRUE(waitFor([&] { return app.connected(); }, 5s));
    app.subscribe("amphix/v1/robots/r/model/#", 1);
    std::this_thread::sleep_for(500ms);
    app.stop();
    return found;
  }

  fs::path root_;
  const afb::Topics topics_ = afb::robotTopics("amphix/v1", "r");
};

}  // namespace

TEST_F(ModelPublisherTest, UploadsOnceAndReplacesOldModels)
{
  Broker broker(binary_, port_);
  ASSERT_TRUE(broker.start());

  std::string first;
  {
    Bridge bridge(port_, topics_, root_);
    bridge.model->setDescription(urdf("big.stl"));
    ASSERT_TRUE(waitFor([&] { return bridge.logged("robot model published"); }, 10s));
    const auto messages = retained();
    ASSERT_TRUE(messages.count(topics_.model_manifest));
    first = messages.at(topics_.model_manifest);
    const auto manifest = afb::decode(first);
    ASSERT_TRUE(manifest);
    EXPECT_EQ((*manifest)["frame"].asString(), "base_link");
    std::size_t parts = 0;
    for (const auto & blob : (*manifest)["blobs"]) {
      std::string data;
      for (unsigned i = 0; i < blob["parts"].asUInt(); ++i, ++parts) {
        const auto topic =
          topics_.model_blob_prefix + blob["sha256"].asString() + "/" + std::to_string(i);
        ASSERT_TRUE(messages.count(topic)) << topic;
        data += messages.at(topic);
      }
      EXPECT_EQ(data.size(), blob["gzip"].asUInt64());
    }
    EXPECT_EQ(parts, 4u);  // the mesh in three, the URDF in one
    EXPECT_EQ(messages.size(), parts + 1);
  }

  // Another run with the same model has nothing to send.
  {
    Bridge bridge(port_, topics_, root_);
    bridge.model->setDescription(urdf("big.stl"));
    EXPECT_TRUE(waitFor([&] { return bridge.logged("up to date"); }, 10s));
    EXPECT_FALSE(bridge.logged("published"));

    // A new description replaces it; nothing of the old model stays on the broker.
    bridge.model->setDescription(urdf("small.stl"));
    ASSERT_TRUE(waitFor([&] { return bridge.logged("robot model published"); }, 10s));
    const auto messages = retained();
    EXPECT_EQ(messages.size(), 3u);  // manifest, URDF, small.stl
    EXPECT_NE(messages.at(topics_.model_manifest), first);
  }
}

TEST_F(ModelPublisherTest, UploadsAgainWhenTheBrokerForgot)
{
  Broker broker(binary_, port_);  // no persistence
  ASSERT_TRUE(broker.start());
  Bridge bridge(port_, topics_, root_);
  bridge.model->setDescription(urdf("small.stl"));
  ASSERT_TRUE(waitFor([&] { return bridge.logged("robot model published"); }, 10s));
  broker.stop();
  ASSERT_TRUE(waitFor([&] { return !bridge.link.connected(); }, 5s));
  ASSERT_TRUE(broker.start());
  ASSERT_TRUE(waitFor([&] { return bridge.link.connected(); }, 20s));
  EXPECT_TRUE(waitFor([&] { return retained().size() == 3; }, 15s));
}
