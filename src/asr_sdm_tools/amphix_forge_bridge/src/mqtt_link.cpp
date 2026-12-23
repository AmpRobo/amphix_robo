#include "amphix_forge_bridge/mqtt_link.hpp"

#include <mosquitto.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace amphix::forge_bridge
{

namespace
{

constexpr auto kFinalPublishTimeout = std::chrono::milliseconds(1500);
/// How long stop() lets the DISCONNECT go out before ending the thread anyway.
constexpr auto kDisconnectTimeout = std::chrono::milliseconds(1000);
constexpr auto kMinBackoff = std::chrono::milliseconds(1000);
constexpr auto kMaxBackoff = std::chrono::milliseconds(15000);
/// One mosquitto_loop() wait; bounds how quickly the thread notices stop().
constexpr int kLoopTimeoutMs = 100;
/// Acknowledged message ids to remember: a few seconds of telemetry, so a waiting thread cannot
/// miss its own.
constexpr std::size_t kAckedIds = 512;

void initLibrary()
{
  static std::once_flag once;
  std::call_once(once, [] { mosquitto_lib_init(); });
}

/// libmosquitto / errno text for `rc`, without the trailing period (it is embedded in sentences).
std::string errorText(int rc)
{
  std::string text = rc == MOSQ_ERR_ERRNO ? std::strerror(errno) : mosquitto_strerror(rc);
  while (!text.empty() && (text.back() == '.' || text.back() == ' ')) {
    text.pop_back();
  }
  return text;
}

bool contains(const std::deque<int> & ids, int id)
{
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

void check(int rc, const std::string & what)
{
  if (rc != MOSQ_ERR_SUCCESS) {
    throw std::runtime_error(what + ": " + mosquitto_strerror(rc));
  }
}

}  // namespace

MqttLink::MqttLink(
  MqttConfig config, ConnectionHandler on_connection, MessageHandler on_message, LogFunction log)
: config_(std::move(config)),
  on_connection_(std::move(on_connection)),
  on_message_(std::move(on_message)),
  log_(std::move(log))
{
}

MqttLink::~MqttLink()
{
  stop();
  if (client_) {
    mosquitto_destroy(client_);
  }
}

void MqttLink::start()
{
  initLibrary();
  client_ = mosquitto_new(config_.client_id.empty() ? nullptr : config_.client_id.c_str(),
                          /*clean_session=*/true, this);
  if (!client_) {
    throw std::runtime_error("mosquitto_new failed");
  }
  mosquitto_int_option(client_, MOSQ_OPT_PROTOCOL_VERSION, MQTT_PROTOCOL_V311);
  if (!config_.username.empty()) {
    check(mosquitto_username_pw_set(
            client_, config_.username.c_str(),
            config_.password.empty() ? nullptr : config_.password.c_str()),
          "broker credentials");
  }
  if (config_.tls) {
    const char * ca_file = config_.ca_file.empty() ? nullptr : config_.ca_file.c_str();
    const char * ca_path = config_.ca_file.empty() ? "/etc/ssl/certs" : nullptr;
    check(mosquitto_tls_set(client_, ca_file, ca_path, nullptr, nullptr, nullptr), "TLS setup");
  }
  if (!config_.will_topic.empty()) {
    check(mosquitto_will_set(
            client_, config_.will_topic.c_str(), static_cast<int>(config_.will_payload.size()),
            config_.will_payload.data(), 1, true),
          "last will");
  }
  mosquitto_connect_callback_set(client_, &MqttLink::onConnect);
  mosquitto_disconnect_callback_set(client_, &MqttLink::onDisconnect);
  mosquitto_message_callback_set(client_, &MqttLink::onMessage);
  mosquitto_publish_callback_set(client_, &MqttLink::onPublish);
  // Publish / subscribe come from other threads while ours runs mosquitto_loop().
  check(mosquitto_threaded_set(client_, true), "threaded mode");

  stopping_ = false;
  disconnecting_ = false;
  started_ = true;
  thread_ = std::thread([this] { run(); });
}

void MqttLink::run()
{
  auto backoff = kMinBackoff;
  bool socket_open = false;
  bool first = true;
  bool reported = false;  // log one line per failure streak, not one per attempt
  while (!stopping_) {
    if (!socket_open) {
      if (disconnecting_) {
        break;
      }
      // Non-blocking connect: the TCP handshake and CONNACK complete inside mosquitto_loop().
      const int rc = first ? mosquitto_connect_async(
                               client_, config_.host.c_str(), config_.port, config_.keepalive_s)
                           : mosquitto_reconnect_async(client_);
      if (rc == MOSQ_ERR_SUCCESS) {
        socket_open = true;
        first = false;
      } else {
        if (!reported) {
          log(LogLevel::Warn, "cannot reach broker " + config_.host + ":" +
                                std::to_string(config_.port) + ": " +
                                errorText(rc) +
                                "; retrying");
          reported = true;
        }
        pause(backoff);
        backoff = std::min(backoff * 2, kMaxBackoff);
        continue;
      }
    }

    const int rc = mosquitto_loop(client_, kLoopTimeoutMs, 1);
    if (reset_backoff_.exchange(false)) {
      backoff = kMinBackoff;
      reported = false;
    }
    if (rc == MOSQ_ERR_SUCCESS) {
      continue;
    }
    // Connection failed or dropped (refused, reset, keepalive timeout, or our DISCONNECT).
    socket_open = false;
    if (connected_.exchange(false) && on_connection_) {
      on_connection_(false, errorText(rc));
    }
    if (disconnecting_ || stopping_) {
      break;
    }
    if (!reported) {
      log(LogLevel::Warn, "broker " + config_.host + ":" + std::to_string(config_.port) + ": " +
                            errorText(rc) +
                            "; retrying");
      reported = true;
    }
    pause(backoff);
    backoff = std::min(backoff * 2, kMaxBackoff);
  }
}

void MqttLink::pause(std::chrono::milliseconds delay)
{
  std::unique_lock lock(pause_mutex_);
  pause_cv_.wait_for(lock, delay, [this] { return stopping_.load(); });
}

void MqttLink::stop(const std::string & final_topic, const std::string & final_payload)
{
  if (!started_.exchange(false)) {
    return;
  }
  if (connected_ && !final_topic.empty()) {
    int mid = 0;
    // Not under publish_mutex_: the ack may arrive first, which the predicate below covers.
    if (mosquitto_publish(client_, &mid, final_topic.c_str(),
                          static_cast<int>(final_payload.size()), final_payload.data(), 1,
                          true) == MOSQ_ERR_SUCCESS) {
      std::unique_lock lock(publish_mutex_);
      published_.wait_for(lock, kFinalPublishTimeout, [&] { return contains(acked_, mid); });
    }
  }
  // Clean DISCONNECT (the broker then drops the last will); our thread writes it out and ends.
  disconnecting_ = true;
  if (mosquitto_disconnect(client_) == MOSQ_ERR_SUCCESS) {
    const auto deadline = std::chrono::steady_clock::now() + kDisconnectTimeout;
    while (connected_ && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  {
    std::lock_guard lock(pause_mutex_);
    stopping_ = true;
  }
  pause_cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  connected_ = false;
}

bool MqttLink::publish(const std::string & topic, const std::string & payload, int qos, bool retain)
{
  if (!client_ || !connected_) {
    return false;
  }
  return mosquitto_publish(client_, nullptr, topic.c_str(), static_cast<int>(payload.size()),
                           payload.data(), qos, retain) == MOSQ_ERR_SUCCESS;
}

bool MqttLink::subscribe(const std::string & topic, int qos)
{
  return client_ && mosquitto_subscribe(client_, nullptr, topic.c_str(), qos) == MOSQ_ERR_SUCCESS;
}

bool MqttLink::publishAcked(
  const std::string & topic, const std::string & payload, bool retain,
  std::chrono::milliseconds timeout, const std::function<bool()> & cancelled)
{
  if (!client_ || !connected_ || (cancelled && cancelled())) {
    return false;
  }
  int mid = 0;
  if (mosquitto_publish(client_, &mid, topic.c_str(), static_cast<int>(payload.size()),
                        payload.data(), 1, retain) != MOSQ_ERR_SUCCESS) {
    return false;
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::unique_lock lock(publish_mutex_);
  while (!contains(acked_, mid)) {
    if (!connected_ || std::chrono::steady_clock::now() >= deadline ||
        (cancelled && cancelled())) {
      return false;
    }
    published_.wait_for(lock, std::chrono::milliseconds(100));
  }
  return true;
}

void MqttLink::onConnect(mosquitto *, void * self, int rc)
{
  auto * link = static_cast<MqttLink *>(self);
  if (rc != 0) {
    // The broker closes the socket next; the thread backs off and retries.
    const std::string reason = mosquitto_connack_string(rc);
    if (reason != link->refusal_) {  // once, not on every retry
      link->log(LogLevel::Warn, "broker refused the connection: " + reason);
      link->refusal_ = reason;
    }
    link->connected_ = false;
    if (link->on_connection_) {
      link->on_connection_(false, reason);
    }
    return;
  }
  link->connected_ = true;
  link->refusal_.clear();
  link->reset_backoff_ = true;
  link->log(LogLevel::Info, "connected to broker " + link->config_.host + ":" +
                              std::to_string(link->config_.port));
  if (link->on_connection_) {
    link->on_connection_(true, {});
  }
}

void MqttLink::onDisconnect(mosquitto *, void * self, int rc)
{
  // Called from mosquitto_loop() on our thread. Report the drop once; run() does the retrying.
  auto * link = static_cast<MqttLink *>(self);
  if (link->connected_.exchange(false) && link->on_connection_) {
    link->on_connection_(false, rc == 0 ? "disconnected" : errorText(rc));
  }
}

void MqttLink::onMessage(mosquitto *, void * self, const mosquitto_message * message)
{
  auto * link = static_cast<MqttLink *>(self);
  if (!link->on_message_ || !message || !message->topic) {
    return;
  }
  const std::string payload(static_cast<const char *>(message->payload),
                            message->payload ? static_cast<std::size_t>(message->payloadlen) : 0);
  link->on_message_(message->topic, payload, message->retain);
}

void MqttLink::onPublish(mosquitto *, void * self, int mid)
{
  auto * link = static_cast<MqttLink *>(self);
  {
    std::lock_guard lock(link->publish_mutex_);
    link->acked_.push_back(mid);
    if (link->acked_.size() > kAckedIds) {
      link->acked_.pop_front();
    }
  }
  link->published_.notify_all();
}

void MqttLink::log(LogLevel level, const std::string & text) const
{
  if (log_) {
    log_(level, text);
  }
}

}  // namespace amphix::forge_bridge
