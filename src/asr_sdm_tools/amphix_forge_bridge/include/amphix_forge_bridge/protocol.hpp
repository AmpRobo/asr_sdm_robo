#pragma once

/// Wire format and pure helpers of the AmphiX Forge bridge (no ROS dependency, unit tested).
///
/// Discovery (UDP, port kDiscoveryPort)
///   app -> broadcast   {"amphix": "discover", "v": 1}
///   bridge -> app      {"amphix": "announce", "v": 1, "id", "name", "model", "host",
///                       "port", "ros_distro", "domain_id", "auth"}
///
/// Link (TCP, port kDefaultPort): one JSON object per line (UTF-8, '\n').
///   app -> bridge      {"op": "hello", "id": 1, "v": 1, "token": "..."}
///   bridge -> app      {"op": "result", "id": 1, "ok": true, "v": 1, "robot": {...descriptor}}
///   app -> bridge      {"op": "command", "id": 2, "command": {"type": "home|run|stop|estop"}}
///   app -> bridge      {"op": "ping", "id": 3}
///   bridge -> app      {"op": "result", "id": N, "ok": bool, "message"?: str}
///   bridge -> app      {"op": "telemetry", "t": ms, "joints": [deg|null], "battery": %|null,
///                       "temperature": degC|null, "mode": "idle|running|homing|estop"}
///   bridge -> app      {"op": "descriptor", "robot": {...descriptor}}   (joint set changed)
///
/// Descriptor: {"id", "name", "model", "joint_names": [str], "joint_limits": [[min, max]],
///              "rate_hz", "temperature_label"}
///
/// Joint positions are sent in degrees for revolute / continuous joints (continuous ones
/// wrapped to [-180, 180)), in millimetres for prismatic joints.
///
/// The app side lives in amphix_forge/backend/robots/bridgeProtocol.ts; keep both in sync.

#include <json/value.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace amphix_forge_bridge
{

constexpr int kProtocolVersion = 1;
constexpr int kDiscoveryPort = 47800;
constexpr int kDefaultPort = 47801;
/// Lines longer than this are rejected (protects the bridge from garbage input).
constexpr std::size_t kMaxLineBytes = 64 * 1024;

constexpr double kDefaultLimitMin = -180.0;
constexpr double kDefaultLimitMax = 180.0;

/// True for "idle", "running", "homing", "estop".
bool isMode(std::string_view mode);

/// One message as a newline-terminated compact JSON line; NaN / inf become null.
std::string encode(const Json::Value & message);

/// Parse one received line; nullopt unless it is a JSON object.
std::optional<Json::Value> decode(std::string_view line);

// ------------------------------------------------------------------ discovery

bool isDiscover(std::string_view datagram);

struct AnnounceInfo
{
  std::string robot_id;
  std::string name;
  std::string model;
  std::string host;
  int port = kDefaultPort;
  std::string ros_distro;
  int domain_id = 0;
  bool auth = false;
};

Json::Value announce(const AnnounceInfo & info);

// ------------------------------------------------------------------ joints

enum class JointType { Revolute, Continuous, Prismatic, Other };

struct JointInfo
{
  JointType type = JointType::Revolute;
  /// In display units (deg or mm).
  std::pair<double, double> limits{kDefaultLimitMin, kDefaultLimitMax};
};

/// Movable joints of a URDF, in document order.
struct UrdfJoints
{
  std::vector<std::string> order;
  std::unordered_map<std::string, JointInfo> info;

  const JointInfo * find(const std::string & name) const;
  bool empty() const { return order.empty(); }
};

/// Movable joints of a URDF string, with limits converted to display units.
/// Returns an empty set when the string is not valid XML.
UrdfJoints parseUrdfJoints(const std::string & urdf);

/// A JointState position (rad or m) in display units; `info` may be null (treated as revolute).
double toDisplay(double value, const JointInfo * info);

/// Joint order shown in the app: the whitelist, else the JointState order, else the URDF's.
std::vector<std::string> selectJoints(
  const std::vector<std::string> & whitelist, const std::vector<std::string> & state_names,
  const UrdfJoints & urdf);

struct DescriptorInfo
{
  std::string robot_id;
  std::string name;
  std::string model;
  double rate_hz = 20.0;
  std::string temperature_label;
};

Json::Value descriptor(
  const DescriptorInfo & info, const std::vector<std::string> & joint_names,
  const UrdfJoints & urdf);

// ------------------------------------------------------------------ mode

struct CommandOutcome
{
  std::string mode;
  /// Set when the command must not be forwarded.
  std::optional<std::string> error;
};

/// Bridge-side mode tracking, same rules as the app's simulator.
CommandOutcome applyCommand(const std::string & mode, const std::string & command);

// ------------------------------------------------------------------ host

/// Hottest thermal zone in degrees Celsius, or nullopt when unavailable.
std::optional<double> readCpuTemperature(
  const std::string & pattern = "/sys/class/thermal/thermal_zone*/temp");

/// sensor_msgs/BatteryState.percentage (0..1, NaN = unknown) as 0..100.
std::optional<double> batteryPercent(double percentage);

/// `value` as a JSON number, or null.
Json::Value nullable(std::optional<double> value);

/// Constant-time string comparison (for the auth token).
bool constantTimeEquals(std::string_view a, std::string_view b);

}  // namespace amphix_forge_bridge
