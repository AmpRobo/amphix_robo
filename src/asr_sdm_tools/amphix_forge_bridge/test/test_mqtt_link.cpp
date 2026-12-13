/// MqttLink against a real mosquitto broker started for the test on a free port.
/// Skipped when no mosquitto binary is installed.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "amphix_forge_bridge/mqtt_link.hpp"

extern char ** environ;

namespace afb = amphix::forge_bridge;
using namespace std::chrono_literals;

namespace
{

std::string findMosquitto()
{
  for (const char * candidate : {"/usr/sbin/mosquitto", "/usr/bin/mosquitto", "/usr/local/sbin/mosquitto"}) {
    if (access(candidate, X_OK) == 0) {
      return candidate;
    }
  }
  return {};
}

int freePort()
{
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  socklen_t len = sizeof(addr);
  getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
  close(fd);
  return ntohs(addr.sin_port);
}

bool portOpen(int port)
{
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<std::uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const bool ok = connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0;
  close(fd);
  return ok;
}

bool waitFor(const std::function<bool()> & condition, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(20ms);
  }
  return condition();
}

/// A private mosquitto on 127.0.0.1:<port>, anonymous, no persistence.
class Broker
{
public:
  Broker(std::string binary, int port) : binary_(std::move(binary)), port_(port)
  {
    dir_ = std::filesystem::temp_directory_path() / ("afb_mqtt_" + std::to_string(port));
    std::filesystem::create_directories(dir_);
    std::ofstream(dir_ / "mosquitto.conf") << "listener " << port << " 127.0.0.1\n"
                                           << "allow_anonymous true\n"
                                           << "persistence false\n";
  }
  ~Broker()
  {
    stop();
    std::filesystem::remove_all(dir_);
  }

  bool start()
  {
    const std::string conf = (dir_ / "mosquitto.conf").string();
    std::vector<char *> argv = {const_cast<char *>(binary_.c_str()), const_cast<char *>("-c"),
                                const_cast<char *>(conf.c_str()), nullptr};
    if (posix_spawn(&pid_, binary_.c_str(), nullptr, nullptr, argv.data(), environ) != 0) {
      pid_ = -1;
      return false;
    }
    return waitFor([this] { return portOpen(port_); }, 5s);
  }

  void stop()
  {
    if (pid_ > 0) {
      kill(pid_, SIGTERM);
      waitpid(pid_, nullptr, 0);
      pid_ = -1;
    }
  }

private:
  std::string binary_;
  int port_;
  std::filesystem::path dir_;
  pid_t pid_ = -1;
};

struct Inbox
{
  struct Message
  {
    std::string topic;
    std::string payload;
    bool retained;
  };

  void push(const std::string & topic, const std::string & payload, bool retained)
  {
    std::lock_guard lock(mutex);
    messages.push_back({topic, payload, retained});
  }

  bool has(const std::string & topic, const std::string & payload, bool retained)
  {
    std::lock_guard lock(mutex);
    for (const auto & m : messages) {
      if (m.topic == topic && m.payload == payload && m.retained == retained) {
        return true;
      }
    }
    return false;
  }

  std::mutex mutex;
  std::vector<Message> messages;
};

afb::MqttConfig config(int port, const std::string & client_id)
{
  afb::MqttConfig c;
  c.host = "127.0.0.1";
  c.port = port;
  c.client_id = client_id;
  return c;
}

class MqttLinkTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    binary_ = findMosquitto();
    if (binary_.empty()) {
      GTEST_SKIP() << "mosquitto is not installed (sudo apt install mosquitto)";
    }
    port_ = freePort();
  }

  std::string binary_;
  int port_ = 0;
};

}  // namespace

TEST_F(MqttLinkTest, PublishSubscribeRetainedAndFinalMessage)
{
  Broker broker(binary_, port_);
  ASSERT_TRUE(broker.start());

  // The "bridge": publishes retained info, then a final offline status on stop.
  auto bridge_config = config(port_, "test-bridge");
  bridge_config.will_topic = "t/robots/r/status";
  bridge_config.will_payload = "{\"online\":false}";
  afb::MqttLink bridge(bridge_config, {}, {});
  bridge.start();
  ASSERT_TRUE(waitFor([&] { return bridge.connected(); }, 5s));
  ASSERT_TRUE(bridge.publish("t/robots/r/info", "{\"name\":\"r\"}", 1, true));

  // The "app" subscribes afterwards: retained info arrives flagged as retained.
  Inbox inbox;
  afb::MqttLink app(
    config(port_, "test-app"), {},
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
    config(port_, "test-early"),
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
