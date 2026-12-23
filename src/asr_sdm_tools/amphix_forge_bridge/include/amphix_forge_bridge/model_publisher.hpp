#pragma once

/// Keeps the robot's 3D model (see robot_model.hpp) on the broker as retained messages, so the app
/// gets it without asking. Works on its own thread: reading and compressing the meshes and a few MB
/// of upload must hold up neither the ROS executor nor the MQTT network thread. No ROS dependency.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "amphix_forge_bridge/discovery.hpp"
#include "amphix_forge_bridge/mqtt_link.hpp"
#include "amphix_forge_bridge/protocol.hpp"
#include "amphix_forge_bridge/robot_model.hpp"

namespace amphix::forge_bridge
{

class ModelPublisher
{
public:
  /// `link` must outlive this object.
  ModelPublisher(
    MqttLink & link, const Topics & topics, std::string frame, PackageResolver resolve,
    LogFunction log = {});
  ~ModelPublisher();

  ModelPublisher(const ModelPublisher &) = delete;
  ModelPublisher & operator=(const ModelPublisher &) = delete;

  void start();
  /// Ends the thread, giving up an upload in progress (it starts over next time).
  void stop();

  /// A new robot_description. The same text again does nothing.
  void setDescription(const std::string & urdf);

  /// Network thread: call after every (re)connect.
  void onConnected();
  /// Network thread: a message on `topics.model_manifest`.
  void onManifest(const std::string & payload, bool retained);

private:
  using SteadyClock = std::chrono::steady_clock;

  void run();
  /// One upload of `model_`; true when the broker has all of it.
  bool upload(std::uint64_t connection);
  /// The description changed, the connection was replaced, or stop() was called.
  bool outdated(std::uint64_t connection) const;
  void log(LogLevel level, const std::string & text) const;

  MqttLink & link_;
  const std::string manifest_topic_;
  const std::string blob_prefix_;
  const std::string frame_;
  const PackageResolver resolve_;
  const LogFunction log_;

  std::thread thread_;
  std::atomic<bool> stopping_{false};
  /// Count of descriptions / connections so far.
  std::atomic<std::uint64_t> description_{0};
  std::atomic<std::uint64_t> connection_{0};

  std::mutex mutex_;
  std::condition_variable changed_;
  std::string urdf_;
  SteadyClock::time_point connected_at_{};
  /// The manifest the broker kept, once it has arrived on this connection.
  std::optional<ManifestSummary> remote_;
  /// `remote_` still matters: nothing was published on this connection yet.
  bool awaiting_remote_ = false;

  /// Thread only.
  std::optional<RobotModel> model_;
  struct BrokerBlob
  {
    /// Parts 0 .. parts-1 may be on the broker.
    std::size_t parts = 0;
    /// All of them are.
    bool complete = false;
  };
  /// By SHA-256.
  std::map<std::string, BrokerBlob> on_broker_;
};

}  // namespace amphix::forge_bridge
