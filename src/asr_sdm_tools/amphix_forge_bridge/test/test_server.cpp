#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "amphix_forge_bridge/protocol.hpp"
#include "amphix_forge_bridge/server.hpp"

namespace afb = amphix_forge_bridge;

namespace
{

class FakeBackend : public afb::BridgeBackend
{
public:
  std::pair<std::uint64_t, Json::Value> descriptor() override
  {
    std::lock_guard lock(mutex);
    Json::Value d(Json::objectValue);
    d["id"] = "fake";
    d["joint_names"].append(joint);
    return {version, d};
  }

  Json::Value telemetry() override
  {
    Json::Value t(Json::objectValue);
    t["t"] = 0;
    t["joints"].append(1.5);
    t["battery"] = Json::Value(Json::nullValue);
    t["temperature"] = 40.0;
    t["mode"] = "idle";
    return t;
  }

  std::pair<bool, std::string> command(const std::string & command) override
  {
    std::lock_guard lock(mutex);
    commands.push_back(command);
    const auto outcome = afb::applyCommand("idle", command);
    return {!outcome.error, outcome.error.value_or("")};
  }

  Json::Value announce(int port) override
  {
    afb::AnnounceInfo info;
    info.robot_id = "fake";
    info.port = port;
    info.auth = true;
    return afb::announce(info);
  }

  void renameJoint(const std::string & name)
  {
    std::lock_guard lock(mutex);
    joint = name;
    ++version;
  }

  std::mutex mutex;
  std::vector<std::string> commands;
  std::string joint = "j";
  std::uint64_t version = 1;
};

/// Minimal blocking line client with a receive timeout.
class LineClient
{
public:
  explicit LineClient(int port)
  {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    timeval tv{2, 0};
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<std::uint16_t>(port));
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    connected_ = connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0;
  }
  ~LineClient() { close(fd_); }

  bool connected() const { return connected_; }

  void send(const std::string & text) { ::send(fd_, text.data(), text.size(), MSG_NOSIGNAL); }

  /// Next JSON line; nullopt on timeout or EOF.
  std::optional<Json::Value> next()
  {
    while (true) {
      const auto pos = buf_.find('\n');
      if (pos != std::string::npos) {
        const std::string line = buf_.substr(0, pos);
        buf_.erase(0, pos + 1);
        return afb::decode(line);
      }
      char chunk[4096];
      const ssize_t n = recv(fd_, chunk, sizeof(chunk), 0);
      if (n <= 0) {
        return std::nullopt;
      }
      buf_.append(chunk, static_cast<std::size_t>(n));
    }
  }

private:
  int fd_ = -1;
  bool connected_ = false;
  std::string buf_;
};

class ServerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    afb::ServerConfig config;
    config.bind_address = "127.0.0.1";
    config.port = 0;
    config.discovery_port = 0;
    config.auth_token = "secret";
    config.telemetry_rate = 50.0;
    config.max_clients = 2;
    server = std::make_unique<afb::BridgeServer>(backend, config);
    server->start();
  }

  FakeBackend backend;
  std::unique_ptr<afb::BridgeServer> server;
};

}  // namespace

TEST_F(ServerTest, RejectsBadToken)
{
  LineClient c(server->port());
  ASSERT_TRUE(c.connected());
  c.send("{\"op\":\"hello\",\"id\":1,\"token\":\"nope\"}\n");
  const auto reply = c.next();
  ASSERT_TRUE(reply);
  EXPECT_FALSE((*reply)["ok"].asBool());
  EXPECT_EQ((*reply)["message"].asString(), "Invalid token");
  EXPECT_FALSE(c.next());  // closed by the bridge
}

TEST_F(ServerTest, RequiresHelloFirst)
{
  LineClient c(server->port());
  c.send("{\"op\":\"ping\",\"id\":1}\n");
  const auto reply = c.next();
  ASSERT_TRUE(reply);
  EXPECT_EQ((*reply)["message"].asString(), "Expected hello");
  EXPECT_FALSE(c.next());
}

TEST_F(ServerTest, Session)
{
  LineClient c(server->port());
  c.send("{\"op\":\"hello\",\"id\":1,\"v\":1,\"token\":\"secret\"}\n");
  const auto hello = c.next();
  ASSERT_TRUE(hello);
  EXPECT_TRUE((*hello)["ok"].asBool());
  EXPECT_EQ((*hello)["robot"]["id"].asString(), "fake");

  c.send(
    "{\"op\":\"command\",\"id\":2,\"command\":{\"type\":\"home\"}}\n"
    "{\"op\":\"command\",\"id\":3,\"command\":{\"type\":\"fly\"}}\n"
    "{\"op\":\"ping\",\"id\":4}\n"
    "{\"op\":\"what\",\"id\":5}\n");
  backend.renameJoint("k");

  std::map<int, bool> results;
  int telemetry = 0;
  bool descriptor_seen = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline &&
         (results.size() < 4 || telemetry < 3 || !descriptor_seen)) {
    const auto m = c.next();
    ASSERT_TRUE(m);
    const std::string op = (*m)["op"].asString();
    if (op == "telemetry") {
      ++telemetry;
      EXPECT_DOUBLE_EQ((*m)["joints"][0].asDouble(), 1.5);
      EXPECT_TRUE((*m)["battery"].isNull());
    } else if (op == "result") {
      results[(*m)["id"].asInt()] = (*m)["ok"].asBool();
    } else if (op == "descriptor") {
      descriptor_seen = true;
      EXPECT_EQ((*m)["robot"]["joint_names"][0].asString(), "k");
    }
  }
  EXPECT_EQ(results, (std::map<int, bool>{{2, true}, {3, false}, {4, true}, {5, false}}));
  EXPECT_GE(telemetry, 3);
  EXPECT_TRUE(descriptor_seen);
  std::lock_guard lock(backend.mutex);
  EXPECT_EQ(backend.commands, (std::vector<std::string>{"home", "fly"}));
}

TEST_F(ServerTest, LimitsClients)
{
  LineClient a(server->port());
  LineClient b(server->port());
  a.send("{\"op\":\"hello\",\"id\":1,\"token\":\"secret\"}\n");
  b.send("{\"op\":\"hello\",\"id\":1,\"token\":\"secret\"}\n");
  ASSERT_TRUE(a.next());
  ASSERT_TRUE(b.next());
  LineClient c(server->port());
  const auto reply = c.next();
  ASSERT_TRUE(reply);
  EXPECT_EQ((*reply)["message"].asString(), "Too many clients");
}

TEST_F(ServerTest, Discovery)
{
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  timeval tv{2, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<std::uint16_t>(server->discoveryPort()));
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  const std::string probe = "{\"amphix\":\"discover\",\"v\":1}";
  sendto(fd, probe.data(), probe.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  char buf[4096];
  const ssize_t n = recv(fd, buf, sizeof(buf), 0);
  close(fd);
  ASSERT_GT(n, 0);
  const auto reply = afb::decode(std::string(buf, static_cast<std::size_t>(n)));
  ASSERT_TRUE(reply);
  EXPECT_EQ((*reply)["amphix"].asString(), "announce");
  EXPECT_EQ((*reply)["port"].asInt(), server->port());
  EXPECT_TRUE((*reply)["auth"].asBool());
}

TEST_F(ServerTest, StopClosesClients)
{
  LineClient c(server->port());
  c.send("{\"op\":\"hello\",\"id\":1,\"token\":\"secret\"}\n");
  ASSERT_TRUE(c.next());
  server->stop();
  while (c.next()) {
  }  // drains queued telemetry, then EOF
  SUCCEED();
}
