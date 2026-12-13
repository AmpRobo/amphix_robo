#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <atomic>
#include <string>

#include "amphix_forge_bridge/discovery.hpp"
#include "amphix_forge_bridge/protocol.hpp"

namespace afb = amphix::forge_bridge;

namespace
{

/// Send `probe` to the responder and return the reply (empty on timeout).
std::string ask(int port, const std::string & probe)
{
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  timeval tv{1, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<std::uint16_t>(port));
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  sendto(fd, probe.data(), probe.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  char buf[4096];
  const ssize_t n = recv(fd, buf, sizeof(buf), 0);
  close(fd);
  return n > 0 ? std::string(buf, static_cast<std::size_t>(n)) : std::string();
}

}  // namespace

TEST(Discovery, AnswersDiscoverAndIgnoresTheRest)
{
  std::atomic<int> calls{0};
  afb::DiscoveryResponder responder(0, [&] {
    ++calls;
    afb::AnnounceInfo info;
    info.robot_id = "snake";
    info.broker_port = 1884;
    return afb::announce(info);
  });
  responder.start();
  ASSERT_GT(responder.port(), 0);

  const auto reply = afb::decode(ask(responder.port(), "{\"amphix\":\"discover\",\"v\":2}"));
  ASSERT_TRUE(reply);
  EXPECT_EQ((*reply)["id"].asString(), "snake");
  EXPECT_EQ((*reply)["broker_port"].asInt(), 1884);

  EXPECT_EQ(ask(responder.port(), "hello"), "");
  EXPECT_EQ(ask(responder.port(), std::string(2000, 'x')), "");
  EXPECT_EQ(calls.load(), 1);

  responder.stop();
  responder.stop();  // idempotent
}
