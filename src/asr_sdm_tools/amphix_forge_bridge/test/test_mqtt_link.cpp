/// MqttLink against a real mosquitto broker started for the test on a free port.
/// Skipped when no mosquitto binary is installed.

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "amphix_forge_bridge/mqtt_link.hpp"
#include "mosquitto_broker.hpp"

namespace afb = amphix::forge_bridge;
using namespace std::chrono_literals;
using afb::test::Broker;
using afb::test::brokerConfig;
using afb::test::Inbox;
using afb::test::waitFor;

using MqttLinkTest = afb::test::BrokerTest;

TEST_F(MqttLinkTest, PublishSubscribeRetainedAndFinalMessage)
{
  Broker broker(binary_, port_);
  ASSERT_TRUE(broker.start());

  // The "bridge": publishes retained info, then a final offline status on stop.
  auto bridge_config = brokerConfig(port_, "test-bridge");
  bridge_config.will_topic = "t/robots/r/status";
  bridge_config.will_payload = "{\"online\":false}";
  afb::MqttLink bridge(bridge_config, {}, {});
  bridge.start();
  ASSERT_TRUE(waitFor([&] { return bridge.connected(); }, 5s));
  ASSERT_TRUE(bridge.publish("t/robots/r/info", "{\"name\":\"r\"}", 1, true));

  // The "app" subscribes afterwards: retained info arrives flagged as retained.
  Inbox inbox;
  afb::MqttLink app(
    brokerConfig(port_, "test-app"), {},
    [&](const std::string & topic, const std::string & payload, bool retained) {
      inbox.push(topic, payload, retained);
    });
  app.start();
  ASSERT_TRUE(waitFor([&] { return app.connected(); }, 5s));
  ASSERT_TRUE(app.subscribe("t/robots/+/#", 1));
  EXPECT_TRUE(waitFor([&] { return inbox.has("t/robots/r/info", "{\"name\":\"r\"}", true); }, 3s));

  // Live (non-retained) traffic.
  ASSERT_TRUE(bridge.publish("t/robots/r/telemetry", "{\"t\":1}", 0, false));
  EXPECT_TRUE(waitFor([&] { return inbox.has("t/robots/r/telemetry", "{\"t\":1}", false); }, 3s));

  // Clean stop publishes the final status before disconnecting.
  bridge.stop("t/robots/r/status", "{\"online\":false,\"t\":2}");
  EXPECT_FALSE(bridge.connected());
  EXPECT_TRUE(waitFor([&] { return inbox.has("t/robots/r/status", "{\"online\":false,\"t\":2}", false); }, 3s));
  EXPECT_FALSE(bridge.publish("t/robots/r/info", "x", 1, true));
  app.stop();
}

TEST_F(MqttLinkTest, ConnectsOnceTheBrokerComesUp)
{
  std::mutex mutex;
  std::condition_variable cv;
  int connects = 0;
  afb::MqttLink link(
    brokerConfig(port_, "test-early"),
    [&](bool connected, const std::string &) {
      if (connected) {
        std::lock_guard lock(mutex);
        ++connects;
        cv.notify_all();
      }
    },
    {});
  link.start();  // no broker yet: must not throw, keeps retrying
  std::this_thread::sleep_for(500ms);
  EXPECT_FALSE(link.connected());

  Broker broker(binary_, port_);
  ASSERT_TRUE(broker.start());
  std::unique_lock lock(mutex);
  EXPECT_TRUE(cv.wait_for(lock, 20s, [&] { return connects > 0; }));
  lock.unlock();

  // Broker restart: the link reconnects by itself.
  broker.stop();
  EXPECT_TRUE(waitFor([&] { return !link.connected(); }, 5s));
  ASSERT_TRUE(broker.start());
  lock.lock();
  EXPECT_TRUE(cv.wait_for(lock, 40s, [&] { return connects > 1; }));
  lock.unlock();
  link.stop();
}

TEST_F(MqttLinkTest, PublishAckedReportsWhetherTheBrokerHasIt)
{
  afb::MqttLink link(brokerConfig(port_, "test-acked"), {}, {});
  EXPECT_FALSE(link.publishAcked("t/x", "1", true, 1s));  // never connected

  Broker broker(binary_, port_);
  ASSERT_TRUE(broker.start());
  link.start();
  ASSERT_TRUE(waitFor([&] { return link.connected(); }, 5s));
  // More than the ids it remembers, with QoS 0 traffic in between.
  for (int i = 0; i < 600; ++i) {
    link.publish("t/telemetry", "x", 0, false);
    ASSERT_TRUE(link.publishAcked("t/x", std::to_string(i), true, 5s)) << i;
  }
  EXPECT_FALSE(link.publishAcked("t/x", "1", true, 5s, [] { return true; }));

  broker.stop();
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(link.publishAcked("t/x", "1", true, 30s));  // gives up with the connection
  EXPECT_LT(std::chrono::steady_clock::now() - start, 10s);
  link.stop();
}
