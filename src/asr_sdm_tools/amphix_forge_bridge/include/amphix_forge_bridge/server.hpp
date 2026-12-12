#pragma once

/// Network side of the bridge: UDP discovery responder and the TCP link (no ROS dependency).
///
/// One background thread runs a poll() loop over the listening socket, the discovery socket and
/// every client. The ROS node supplies a BridgeBackend; its methods are called from that thread
/// and must be thread-safe.

#include <json/value.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <utility>

#include "amphix_forge_bridge/protocol.hpp"

namespace amphix_forge_bridge
{

class BridgeBackend
{
public:
  virtual ~BridgeBackend() = default;
  /// (version, descriptor); the version changes whenever the descriptor does.
  virtual std::pair<std::uint64_t, Json::Value> descriptor() = 0;
  /// Current telemetry message ("op" is added by the server).
  virtual Json::Value telemetry() = 0;
  /// Run a command; (ok, message).
  virtual std::pair<bool, std::string> command(const std::string & command) = 0;
  /// Discovery reply for a bridge listening on `port`.
  virtual Json::Value announce(int port) = 0;
};

struct ServerConfig
{
  std::string bind_address = "0.0.0.0";
  /// 0 = any free port (tests).
  int port = kDefaultPort;
  bool discovery_enabled = true;
  int discovery_port = kDiscoveryPort;
  std::string auth_token;
  double telemetry_rate = 20.0;
  std::size_t max_clients = 8;
};

enum class LogLevel { Debug, Info, Warn };
using LogFunction = std::function<void(LogLevel, const std::string &)>;

class BridgeServer
{
public:
  BridgeServer(BridgeBackend & backend, ServerConfig config, LogFunction log = {});
  ~BridgeServer();

  BridgeServer(const BridgeServer &) = delete;
  BridgeServer & operator=(const BridgeServer &) = delete;

  /// Bind the sockets (throws std::system_error) and start the network thread.
  void start();
  /// Close every connection and join the thread. Safe to call more than once.
  void stop();

  /// Bound ports (useful when the config asked for port 0).
  int port() const { return bound_port_; }
  int discoveryPort() const { return bound_discovery_port_; }

private:
  void closeSockets();

  BridgeBackend & backend_;
  ServerConfig config_;
  LogFunction log_;
  int listen_fd_ = -1;
  int udp_fd_ = -1;
  int wake_fd_ = -1;
  int bound_port_ = 0;
  int bound_discovery_port_ = 0;
  std::atomic<bool> stopping_{false};
  std::thread thread_;
};

}  // namespace amphix_forge_bridge
