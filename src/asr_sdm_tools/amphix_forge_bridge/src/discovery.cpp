#include "amphix_forge_bridge/discovery.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "amphix_forge_bridge/protocol.hpp"

namespace amphix::forge_bridge
{

namespace
{

constexpr std::size_t kMaxDatagramBytes = 1024;
/// Upper bound on one poll() wait, so stop() is noticed even without the wake fd.
constexpr int kMaxPollMilliseconds = 200;

[[noreturn]] void throwErrno(const std::string & what)
{
  throw std::system_error(errno, std::generic_category(), what);
}

}  // namespace

DiscoveryResponder::DiscoveryResponder(
  int port, std::function<Json::Value()> reply, LogFunction log)
: port_(port), reply_(std::move(reply)), log_(std::move(log))
{
}

DiscoveryResponder::~DiscoveryResponder() { stop(); }

void DiscoveryResponder::start()
{
  try {
    udp_fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (udp_fd_ < 0) {
      throwErrno("socket");
    }
    const int one = 1;
    setsockopt(udp_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(udp_fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
    sockaddr_in any{};
    any.sin_family = AF_INET;
    any.sin_addr.s_addr = htonl(INADDR_ANY);
    any.sin_port = htons(static_cast<std::uint16_t>(port_));
    if (bind(udp_fd_, reinterpret_cast<sockaddr *>(&any), sizeof(any)) != 0) {
      throwErrno("bind udp " + std::to_string(port_));
    }
    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    getsockname(udp_fd_, reinterpret_cast<sockaddr *>(&bound), &len);
    bound_port_ = ntohs(bound.sin_port);

    wake_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake_fd_ < 0) {
      throwErrno("eventfd");
    }
  } catch (...) {
    closeSockets();
    throw;
  }
  stopping_ = false;
  thread_ = std::thread([this] { run(); });
}

void DiscoveryResponder::stop()
{
  stopping_ = true;
  if (wake_fd_ >= 0) {
    const std::uint64_t one = 1;
    [[maybe_unused]] auto n = write(wake_fd_, &one, sizeof(one));
  }
  if (thread_.joinable()) {
    thread_.join();
  }
  closeSockets();
}

void DiscoveryResponder::run()
{
  pollfd fds[2] = {{wake_fd_, POLLIN, 0}, {udp_fd_, POLLIN, 0}};
  char buf[2048];
  while (!stopping_) {
    if (poll(fds, 2, kMaxPollMilliseconds) < 0 && errno != EINTR) {
      if (log_) {
        log_(LogLevel::Warn, std::string("discovery poll failed: ") + std::strerror(errno));
      }
      return;
    }
    if (stopping_ || !(fds[1].revents & POLLIN)) {
      continue;
    }
    while (true) {
      sockaddr_in from{};
      socklen_t len = sizeof(from);
      const ssize_t n = recvfrom(
        udp_fd_, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &len);
      if (n < 0) {
        break;
      }
      if (static_cast<std::size_t>(n) > kMaxDatagramBytes ||
          !isDiscover(std::string_view(buf, static_cast<std::size_t>(n)))) {
        continue;
      }
      const std::string reply = encode(reply_());
      sendto(
        udp_fd_, reply.data(), reply.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), len);
    }
  }
}

void DiscoveryResponder::closeSockets()
{
  for (int * fd : {&udp_fd_, &wake_fd_}) {
    if (*fd >= 0) {
      close(*fd);
      *fd = -1;
    }
  }
}

}  // namespace amphix::forge_bridge
