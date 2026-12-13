#pragma once

/// LAN discovery responder: answers `{"amphix": "discover"}` broadcasts on a UDP port with the
/// bridge's announce message (which names the broker it uses). No ROS / MQTT dependency.

#include <json/value.h>

#include <atomic>
#include <functional>
#include <string>
#include <thread>

namespace amphix::forge_bridge
{

enum class LogLevel { Debug, Info, Warn };
using LogFunction = std::function<void(LogLevel, const std::string &)>;

class DiscoveryResponder
{
public:
  /// `reply` builds the announce message; it is called from the responder thread.
  DiscoveryResponder(int port, std::function<Json::Value()> reply, LogFunction log = {});
  ~DiscoveryResponder();

  DiscoveryResponder(const DiscoveryResponder &) = delete;
  DiscoveryResponder & operator=(const DiscoveryResponder &) = delete;

  /// Bind the socket (throws std::system_error) and start the thread.
  void start();
  /// Stop the thread and close the socket. Safe to call more than once.
  void stop();

  /// Bound port (useful when constructed with port 0).
  int port() const { return bound_port_; }

private:
  void run();
  void closeSockets();

  int port_;
  std::function<Json::Value()> reply_;
  LogFunction log_;
  int udp_fd_ = -1;
  int wake_fd_ = -1;
  int bound_port_ = 0;
  std::atomic<bool> stopping_{false};
  std::thread thread_;
};

}  // namespace amphix::forge_bridge
