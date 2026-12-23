#pragma once

/// Thin wrapper around libmosquitto: one connection with a last will, automatic reconnects and
/// thread-safe publish / subscribe. The connection is driven by our own thread (mosquitto_loop +
/// explicit reconnects with backoff), because libmosquitto's loop_start thread gives up when the
/// very first connection attempt fails, e.g. when the robot boots before the broker. No ROS
/// dependency.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "amphix_forge_bridge/discovery.hpp"

struct mosquitto;
struct mosquitto_message;

namespace amphix::forge_bridge
{

struct MqttConfig
{
  std::string host = "localhost";
  int port = 1883;
  bool tls = false;
  /// TLS: CA bundle; empty = the system store (/etc/ssl/certs).
  std::string ca_file;
  std::string username;
  std::string password;
  std::string client_id;
  int keepalive_s = 15;
  /// Published by the broker (retained, QoS 1) if the connection drops without a clean stop().
  std::string will_topic;
  std::string will_payload;
};

class MqttLink
{
public:
  /// Called on the network thread after every (re)connect / disconnect.
  using ConnectionHandler = std::function<void(bool connected, const std::string & reason)>;
  /// Called on the network thread for each received message.
  using MessageHandler =
    std::function<void(const std::string & topic, const std::string & payload, bool retained)>;

  MqttLink(MqttConfig config, ConnectionHandler on_connection, MessageHandler on_message,
           LogFunction log = {});
  ~MqttLink();

  MqttLink(const MqttLink &) = delete;
  MqttLink & operator=(const MqttLink &) = delete;

  /// Configure the client and start connecting in the background (throws std::runtime_error on
  /// invalid settings, e.g. an unreadable CA file). Connection failures are retried forever.
  void start();

  /// Publish `final_payload` (retained, QoS 1) to `final_topic` if connected, wait briefly for
  /// it to go out, then disconnect cleanly (the broker then drops the last will).
  void stop(const std::string & final_topic = {}, const std::string & final_payload = {});

  bool connected() const { return connected_; }

  /// Thread-safe; false when not connected or the client refused the message.
  bool publish(const std::string & topic, const std::string & payload, int qos, bool retain);
  bool subscribe(const std::string & topic, int qos);

  /// Publish at QoS 1 and wait until the broker has acknowledged it. False when that takes longer
  /// than `timeout`, the connection drops, or `cancelled` returns true (checked every 100 ms).
  /// Not from the network thread, i.e. not from a handler: it would wait for itself.
  bool publishAcked(const std::string & topic, const std::string & payload, bool retain,
                    std::chrono::milliseconds timeout, const std::function<bool()> & cancelled = {});

private:
  static void onConnect(mosquitto *, void * self, int rc);
  static void onDisconnect(mosquitto *, void * self, int rc);
  static void onMessage(mosquitto *, void * self, const mosquitto_message * message);
  static void onPublish(mosquitto *, void * self, int mid);

  void run();
  /// Sleep up to `delay`, returning early when stop() is called.
  void pause(std::chrono::milliseconds delay);
  void log(LogLevel level, const std::string & text) const;

  MqttConfig config_;
  ConnectionHandler on_connection_;
  MessageHandler on_message_;
  LogFunction log_;
  mosquitto * client_ = nullptr;
  std::atomic<bool> connected_{false};
  std::atomic<bool> started_{false};
  /// stop() asked for a clean DISCONNECT: the thread ends once it has gone out.
  std::atomic<bool> disconnecting_{false};
  /// Hard stop for the thread (also ends backoff waits).
  std::atomic<bool> stopping_{false};
  /// Set on a successful CONNACK: the next failure starts backing off from the shortest delay.
  std::atomic<bool> reset_backoff_{false};
  /// Why the broker refused the last attempts, already logged. Network thread only.
  std::string refusal_;
  std::thread thread_;
  std::mutex pause_mutex_;
  std::condition_variable pause_cv_;
  std::mutex publish_mutex_;
  std::condition_variable published_;
  /// Message ids acknowledged lately, oldest first (ids start over at 1 after 65535).
  std::deque<int> acked_;
};

}  // namespace amphix::forge_bridge
