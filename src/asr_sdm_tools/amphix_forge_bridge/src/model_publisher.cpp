#include "amphix_forge_bridge/model_publisher.hpp"

#include <algorithm>
#include <exception>
#include <utility>

namespace amphix::forge_bridge
{

namespace
{

/// The broker sends the retained manifest right after the subscription; none by now = there is none.
constexpr auto kManifestWait = std::chrono::seconds(3);
/// For one chunk to be acknowledged. Generous: 100 KB take 25 s at 32 kbit/s.
constexpr auto kChunkTimeout = std::chrono::seconds(60);
constexpr auto kRetryDelay = std::chrono::seconds(10);

std::string megabytes(std::size_t bytes)
{
  const auto tenths = (bytes * 10 + 500000) / 1000000;
  return std::to_string(tenths / 10) + "." + std::to_string(tenths % 10) + " MB";
}

}  // namespace

ModelPublisher::ModelPublisher(
  MqttLink & link, const Topics & topics, std::string frame, PackageResolver resolve,
  LogFunction log)
: link_(link),
  manifest_topic_(topics.model_manifest),
  blob_prefix_(topics.model_blob_prefix),
  frame_(std::move(frame)),
  resolve_(std::move(resolve)),
  log_(std::move(log))
{
}

ModelPublisher::~ModelPublisher() { stop(); }

void ModelPublisher::start()
{
  if (!thread_.joinable()) {
    stopping_ = false;
    thread_ = std::thread([this] { run(); });
  }
}

void ModelPublisher::stop()
{
  {
    std::lock_guard lock(mutex_);
    stopping_ = true;
  }
  changed_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void ModelPublisher::setDescription(const std::string & urdf)
{
  {
    std::lock_guard lock(mutex_);
    if (urdf == urdf_) {
      return;
    }
    urdf_ = urdf;
    ++description_;
  }
  changed_.notify_all();
}

void ModelPublisher::onConnected()
{
  {
    std::lock_guard lock(mutex_);
    remote_.reset();
    awaiting_remote_ = true;
    connected_at_ = SteadyClock::now();
    ++connection_;
  }
  link_.subscribe(manifest_topic_, 1);
  changed_.notify_all();
}

void ModelPublisher::onManifest(const std::string & payload, bool retained)
{
  if (!retained) {
    return;  // our own publish coming back
  }
  {
    std::lock_guard lock(mutex_);
    if (!awaiting_remote_) {
      return;
    }
    remote_ = parseManifest(payload);
  }
  changed_.notify_all();
}

bool ModelPublisher::outdated(std::uint64_t connection) const
{
  return stopping_ || connection_ != connection || !link_.connected();
}

void ModelPublisher::run()
{
  std::uint64_t built = 0;     // description_ that model_ was made from
  std::uint64_t uploaded = 0;  // connection_ on which the broker got all of model_
  std::unique_lock lock(mutex_);
  while (!stopping_) {
    if (description_ != built) {
      built = description_;
      const std::string urdf = urdf_;
      lock.unlock();
      try {
        model_ = buildRobotModel(urdf, frame_, resolve_, {}, [&] {
          return stopping_ || description_ != built;
        });
      } catch (const std::exception & err) {
        model_.reset();
        log(LogLevel::Warn, std::string("cannot prepare the robot model: ") + err.what());
      }
      if (model_ && !model_->missing.empty()) {
        log(LogLevel::Warn, "robot model: " + std::to_string(model_->missing.size()) +
                              " file(s) missing or unsupported, e.g. " + model_->missing.front());
      }
      uploaded = 0;
      lock.lock();
      continue;
    }
    const std::uint64_t connection = connection_;
    if (!model_ || connection == 0 || uploaded == connection || !link_.connected()) {
      // A reconnect notifies; link_.connected() turning true is always followed by onConnected().
      changed_.wait(lock, [&] {
        return stopping_ || description_ != built || connection_ != connection;
      });
      continue;
    }
    if (awaiting_remote_) {
      changed_.wait_until(lock, connected_at_ + kManifestWait, [&] {
        return stopping_ || description_ != built || connection_ != connection || remote_;
      });
      if (stopping_ || description_ != built || connection_ != connection) {
        continue;
      }
      awaiting_remote_ = false;
      on_broker_.clear();
      if (remote_) {
        for (const auto & [sha, parts] : remote_->blobs) {
          on_broker_[sha] = {parts, true};
        }
      }
      if (remote_ && remote_->revision == model_->revision) {
        log(LogLevel::Info, "robot model on the broker is up to date");
        uploaded = connection;
        continue;
      }
    }
    lock.unlock();
    const bool done = upload(connection);
    lock.lock();
    if (done) {
      uploaded = connection;
    } else {
      changed_.wait_for(lock, kRetryDelay, [&] {
        return stopping_ || description_ != built || connection_ != connection;
      });
    }
  }
}

bool ModelPublisher::upload(std::uint64_t connection)
{
  const std::uint64_t description = description_;
  const auto cancelled = [&] { return outdated(connection) || description_ != description; };
  const auto send = [&](const std::string & topic, std::string_view payload) {
    return link_.publishAcked(topic, std::string(payload), true, kChunkTimeout, cancelled);
  };

  std::size_t sent = 0;
  for (const auto & [sha, blob] : model_->blobs) {
    auto & state = on_broker_[sha];
    if (state.complete && state.parts == blob.parts()) {
      continue;
    }
    // Listed before it is complete, so that a model given up halfway is cleaned up as well.
    state = {std::max(state.parts, blob.parts()), false};
    for (std::size_t i = 0; i < blob.parts(); ++i) {
      if (!send(blob_prefix_ + sha + "/" + std::to_string(i), blob.part(i))) {
        return false;
      }
    }
    state = {blob.parts(), true};
    sent += blob.gzip.size();
  }
  // Last: whoever reads the manifest finds every blob it lists.
  if (!send(manifest_topic_, encode(manifestMessage(*model_)))) {
    return false;
  }
  for (auto it = on_broker_.begin(); it != on_broker_.end();) {
    if (model_->blobs.count(it->first)) {
      ++it;
      continue;
    }
    for (std::size_t i = 0; i < it->second.parts; ++i) {
      if (!send(blob_prefix_ + it->first + "/" + std::to_string(i), {})) {
        return false;
      }
    }
    it = on_broker_.erase(it);
  }
  log(LogLevel::Info, "robot model published: " + std::to_string(model_->files.size()) +
                        " file(s), " + megabytes(sent) + " sent");
  return true;
}

void ModelPublisher::log(LogLevel level, const std::string & text) const
{
  if (log_) {
    log_(level, text);
  }
}

}  // namespace amphix::forge_bridge
