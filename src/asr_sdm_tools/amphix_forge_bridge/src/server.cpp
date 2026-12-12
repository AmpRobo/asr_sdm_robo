#include "amphix_forge_bridge/server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace amphix_forge_bridge
{

namespace
{

using Clock = std::chrono::steady_clock;

constexpr auto kHelloTimeout = std::chrono::seconds(5);
/// While this much output is still queued for a client, its telemetry frames are skipped.
constexpr std::size_t kSkipFrameBytes = 256 * 1024;
/// A client this far behind is not reading at all: drop it.
constexpr std::size_t kDropClientBytes = 2 * 1024 * 1024;
/// Upper bound on one poll() wait, so stop() is noticed even without the wake fd.
constexpr int kMaxPollMilliseconds = 100;
constexpr std::size_t kMaxDatagramBytes = 1024;

[[noreturn]] void throwErrno(const std::string & what)
{
  throw std::system_error(errno, std::generic_category(), what);
}

int boundPort(int fd)
{
  sockaddr_in addr{};
  socklen_t len = sizeof(addr);
  if (getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len) != 0) {
    return 0;
  }
  return ntohs(addr.sin_port);
}

std::string peerName(const sockaddr_in & addr)
{
  char ip[INET_ADDRSTRLEN] = {};
  inet_ntop(AF_INET, &addr.sin_addr, ip, sizeof(ip));
  return std::string(ip) + ":" + std::to_string(ntohs(addr.sin_port));
}

std::string str(const Json::Value & v) { return v.isString() ? v.asString() : std::string(); }

Json::Value result(const Json::Value & id, bool ok, const std::string & message = {})
{
  Json::Value r(Json::objectValue);
  r["op"] = "result";
  r["id"] = id;
  r["ok"] = ok;
  if (!message.empty()) {
    r["message"] = message;
  }
  return r;
}

struct Client
{
  int fd = -1;
  std::string peer;
  std::string rbuf;
  std::string wbuf;
  bool authed = false;
  /// Close once `wbuf` is flushed (after a refusal).
  bool closing = false;
  bool dead = false;
  Clock::time_point hello_deadline;
  std::uint64_t version = 0;
};

class EventLoop
{
public:
  EventLoop(
    BridgeBackend & backend, const ServerConfig & config, const LogFunction & log, int listen_fd,
    int udp_fd, int wake_fd, int port, const std::atomic<bool> & stopping)
  : backend_(backend),
    config_(config),
    log_(log),
    listen_fd_(listen_fd),
    udp_fd_(udp_fd),
    wake_fd_(wake_fd),
    port_(port),
    stopping_(stopping)
  {
  }

  void run()
  {
    const auto period = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / std::clamp(config_.telemetry_rate, 0.5, 100.0)));
    auto next_tick = Clock::now() + period;

    std::vector<pollfd> fds;
    while (!stopping_) {
      fds.clear();
      fds.push_back({wake_fd_, POLLIN, 0});
      fds.push_back({listen_fd_, POLLIN, 0});
      fds.push_back({udp_fd_, POLLIN, 0});  // poll() ignores negative fds
      const std::size_t polled = clients_.size();
      for (const auto & c : clients_) {
        const short events = static_cast<short>(POLLIN | (c->wbuf.empty() ? 0 : POLLOUT));
        fds.push_back({c->fd, events, 0});
      }

      auto wake_at = next_tick;
      for (const auto & c : clients_) {
        if (!c->authed) {
          wake_at = std::min(wake_at, c->hello_deadline);
        }
      }
      const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(wake_at - Clock::now());
      const int timeout = static_cast<int>(std::clamp<std::int64_t>(wait.count(), 0, kMaxPollMilliseconds));

      if (poll(fds.data(), fds.size(), timeout) < 0 && errno != EINTR) {
        log(LogLevel::Warn, std::string("poll failed: ") + std::strerror(errno));
        break;
      }
      if (stopping_) {
        break;
      }
      if (fds[0].revents & POLLIN) {
        std::uint64_t drained = 0;
        [[maybe_unused]] auto n = read(wake_fd_, &drained, sizeof(drained));
      }
      if (fds[1].revents & POLLIN) {
        acceptClients();
      }
      if (fds[2].revents & POLLIN) {
        answerDiscovery();
      }
      for (std::size_t i = 0; i < polled; ++i) {
        Client & c = *clients_[i];
        const short revents = fds[3 + i].revents;
        if (revents & POLLIN) {
          readClient(c);
        } else if (revents & (POLLERR | POLLHUP | POLLNVAL)) {
          c.dead = true;
        }
        if (!c.dead && (revents & POLLOUT)) {
          flush(c);
        }
      }

      const auto now = Clock::now();
      for (const auto & c : clients_) {
        if (!c->authed && !c->closing && now >= c->hello_deadline) {
          c->dead = true;
        }
      }
      if (now >= next_tick) {
        next_tick += period;
        if (next_tick < now) {
          next_tick = now + period;  // fell behind: skip frames instead of bursting
        }
        streamTelemetry();
      }
      reap();
    }

    for (const auto & c : clients_) {
      close(c->fd);
    }
    clients_.clear();
  }

private:
  void log(LogLevel level, const std::string & message) const
  {
    if (log_) {
      log_(level, message);
    }
  }

  void acceptClients()
  {
    while (true) {
      sockaddr_in addr{};
      socklen_t len = sizeof(addr);
      const int fd =
        accept4(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len, SOCK_NONBLOCK | SOCK_CLOEXEC);
      if (fd < 0) {
        if (errno == EINTR || errno == ECONNABORTED) {
          continue;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
          log(LogLevel::Warn, std::string("accept failed: ") + std::strerror(errno));
        }
        return;
      }
      const int one = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      if (clients_.size() >= config_.max_clients) {
        const std::string line = encode(result(0, false, "Too many clients"));
        [[maybe_unused]] auto n = send(fd, line.data(), line.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
        close(fd);
        log(LogLevel::Warn, peerName(addr) + " refused: too many clients");
        continue;
      }
      auto client = std::make_unique<Client>();
      client->fd = fd;
      client->peer = peerName(addr);
      client->hello_deadline = Clock::now() + kHelloTimeout;
      clients_.push_back(std::move(client));
    }
  }

  void answerDiscovery()
  {
    char buf[2048];
    while (true) {
      sockaddr_in from{};
      socklen_t len = sizeof(from);
      const ssize_t n =
        recvfrom(udp_fd_, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &len);
      if (n < 0) {
        return;
      }
      if (static_cast<std::size_t>(n) > kMaxDatagramBytes ||
          !isDiscover(std::string_view(buf, static_cast<std::size_t>(n)))) {
        continue;
      }
      const std::string reply = encode(backend_.announce(port_));
      sendto(
        udp_fd_, reply.data(), reply.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), len);
    }
  }

  void readClient(Client & c)
  {
    char buf[16384];
    const ssize_t n = recv(c.fd, buf, sizeof(buf), 0);
    if (n == 0) {
      c.dead = true;
      return;
    }
    if (n < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        c.dead = true;
      }
      return;
    }
    c.rbuf.append(buf, static_cast<std::size_t>(n));
    std::size_t pos;
    while (!c.dead && !c.closing && (pos = c.rbuf.find('\n')) != std::string::npos) {
      const std::string line = c.rbuf.substr(0, pos);
      c.rbuf.erase(0, pos + 1);
      handleLine(c, line);
    }
    if (c.rbuf.size() > kMaxLineBytes) {
      log(LogLevel::Debug, c.peer + ": line too long");
      c.dead = true;
      return;
    }
    flush(c);
  }

  void handleLine(Client & c, const std::string & line)
  {
    const auto message = decode(line);
    if (!c.authed) {
      handshake(c, message);
      return;
    }
    if (!message) {
      return;
    }
    const Json::Value id = message->get("id", 0);
    const std::string op = str((*message)["op"]);
    if (op == "ping") {
      queue(c, result(id, true));
    } else if (op == "command") {
      const Json::Value & command = (*message)["command"];
      const std::string type = command.isObject() ? str(command["type"]) : std::string();
      if (type.empty()) {
        queue(c, result(id, false, "Missing command type"));
        return;
      }
      const auto [ok, text] = backend_.command(type);
      queue(c, result(id, ok, text));
    } else {
      queue(c, result(id, false, "Unknown op \"" + op + "\""));
    }
  }

  void handshake(Client & c, const std::optional<Json::Value> & message)
  {
    if (!message || str((*message)["op"]) != "hello") {
      queue(c, result(0, false, "Expected hello"));
      c.closing = true;
      return;
    }
    const Json::Value id = message->get("id", 0);
    const std::string token = str((*message)["token"]);
    if (!config_.auth_token.empty() && !constantTimeEquals(config_.auth_token, token)) {
      log(LogLevel::Warn, c.peer + " rejected: invalid token");
      queue(c, result(id, false, "Invalid token"));
      c.closing = true;
      return;
    }
    auto [version, robot] = backend_.descriptor();
    Json::Value reply = result(id, true);
    reply["v"] = kProtocolVersion;
    reply["robot"] = robot;
    c.version = version;
    c.authed = true;
    queue(c, reply);
    log(LogLevel::Info, c.peer + " connected");
  }

  void streamTelemetry()
  {
    const bool any = std::any_of(clients_.begin(), clients_.end(), [](const auto & c) {
      return c->authed && !c->closing && !c->dead;
    });
    if (!any) {
      return;
    }
    const auto [version, robot] = backend_.descriptor();
    Json::Value frame = backend_.telemetry();
    frame["op"] = "telemetry";
    const std::string frame_line = encode(frame);
    for (const auto & c : clients_) {
      if (!c->authed || c->closing || c->dead) {
        continue;
      }
      if (c->version != version) {
        c->version = version;
        Json::Value message(Json::objectValue);
        message["op"] = "descriptor";
        message["robot"] = robot;
        queue(*c, message);
      }
      if (c->wbuf.size() < kSkipFrameBytes) {
        c->wbuf += frame_line;
      }
      flush(*c);
    }
  }

  void queue(Client & c, const Json::Value & message)
  {
    c.wbuf += encode(message);
    if (c.wbuf.size() > kDropClientBytes) {
      log(LogLevel::Warn, c.peer + " is not reading: dropped");
      c.dead = true;
    }
  }

  void flush(Client & c)
  {
    while (!c.dead && !c.wbuf.empty()) {
      const ssize_t n = send(c.fd, c.wbuf.data(), c.wbuf.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
      if (n > 0) {
        c.wbuf.erase(0, static_cast<std::size_t>(n));
      } else if (n < 0 && errno == EINTR) {
        continue;
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return;
      } else {
        c.dead = true;
      }
    }
    if (c.closing && c.wbuf.empty()) {
      c.dead = true;
    }
  }

  void reap()
  {
    auto it = std::remove_if(clients_.begin(), clients_.end(), [this](const auto & c) {
      if (!c->dead) {
        return false;
      }
      close(c->fd);
      if (c->authed) {
        log(LogLevel::Info, c->peer + " disconnected");
      }
      return true;
    });
    clients_.erase(it, clients_.end());
  }

  BridgeBackend & backend_;
  const ServerConfig & config_;
  const LogFunction & log_;
  int listen_fd_;
  int udp_fd_;
  int wake_fd_;
  int port_;
  const std::atomic<bool> & stopping_;
  std::vector<std::unique_ptr<Client>> clients_;
};

}  // namespace

BridgeServer::BridgeServer(BridgeBackend & backend, ServerConfig config, LogFunction log)
: backend_(backend), config_(std::move(config)), log_(std::move(log))
{
}

BridgeServer::~BridgeServer() { stop(); }

void BridgeServer::start()
{
  try {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<std::uint16_t>(config_.port));
    if (inet_pton(AF_INET, config_.bind_address.c_str(), &addr.sin_addr) != 1) {
      throw std::invalid_argument("bind_address is not an IPv4 address: " + config_.bind_address);
    }
    const int one = 1;

    listen_fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listen_fd_ < 0) {
      throwErrno("socket");
    }
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      throwErrno("bind tcp " + config_.bind_address + ":" + std::to_string(config_.port));
    }
    if (listen(listen_fd_, 16) != 0) {
      throwErrno("listen");
    }
    bound_port_ = boundPort(listen_fd_);

    if (config_.discovery_enabled) {
      udp_fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
      if (udp_fd_ < 0) {
        throwErrno("socket");
      }
      setsockopt(udp_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
      setsockopt(udp_fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
      sockaddr_in any{};
      any.sin_family = AF_INET;
      any.sin_addr.s_addr = htonl(INADDR_ANY);
      any.sin_port = htons(static_cast<std::uint16_t>(config_.discovery_port));
      if (bind(udp_fd_, reinterpret_cast<sockaddr *>(&any), sizeof(any)) != 0) {
        throwErrno("bind udp " + std::to_string(config_.discovery_port));
      }
      bound_discovery_port_ = boundPort(udp_fd_);
    }

    wake_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake_fd_ < 0) {
      throwErrno("eventfd");
    }
  } catch (...) {
    closeSockets();
    throw;
  }

  if (log_) {
    std::string line =
      "listening on tcp://" + config_.bind_address + ":" + std::to_string(bound_port_);
    line += udp_fd_ >= 0 ? ", discovery on udp/" + std::to_string(bound_discovery_port_)
                         : std::string(", discovery off");
    line += config_.auth_token.empty() ? ", no token" : ", token required";
    log_(LogLevel::Info, line);
  }

  stopping_ = false;
  thread_ = std::thread([this] {
    EventLoop(backend_, config_, log_, listen_fd_, udp_fd_, wake_fd_, bound_port_, stopping_).run();
  });
}

void BridgeServer::stop()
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

void BridgeServer::closeSockets()
{
  for (int * fd : {&listen_fd_, &udp_fd_, &wake_fd_}) {
    if (*fd >= 0) {
      close(*fd);
      *fd = -1;
    }
  }
}

}  // namespace amphix_forge_bridge
