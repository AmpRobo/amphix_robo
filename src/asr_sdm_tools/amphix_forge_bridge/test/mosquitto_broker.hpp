#pragma once

/// A real mosquitto broker for tests, started on a free port.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "amphix_forge_bridge/mqtt_link.hpp"

extern char ** environ;

namespace amphix::forge_bridge::test
{

using namespace std::chrono_literals;

inline std::string findMosquitto()
{
  for (const char * candidate : {"/usr/sbin/mosquitto", "/usr/bin/mosquitto", "/usr/local/sbin/mosquitto"}) {
    if (access(candidate, X_OK) == 0) {
      return candidate;
    }
  }
  return {};
}

inline int freePort()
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

inline bool portOpen(int port)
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

inline bool waitFor(const std::function<bool()> & condition, std::chrono::milliseconds timeout)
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

inline MqttConfig brokerConfig(int port, const std::string & client_id)
{
  MqttConfig c;
  c.host = "127.0.0.1";
  c.port = port;
  c.client_id = client_id;
  return c;
}

/// Skips the test when no mosquitto binary is installed.
class BrokerTest : public ::testing::Test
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

}  // namespace amphix::forge_bridge::test
