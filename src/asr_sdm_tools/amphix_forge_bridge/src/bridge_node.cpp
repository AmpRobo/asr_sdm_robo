/// ROS 2 node: gathers robot state for AmphiX Forge and forwards its commands.
///
/// Subscribes
///   joint_state_topic        sensor_msgs/JointState      joint positions
///   robot_description_topic  std_msgs/String (latched)   joint types and limits
///   battery_topic            sensor_msgs/BatteryState    battery percentage
///   temperature_topic        sensor_msgs/Temperature     temperature (else CPU thermal zones)
///   mode_topic               std_msgs/String             robot-reported mode, overrides tracking
/// Publishes
///   command_topic            std_msgs/String             "home" | "run" | "stop" | "estop"
///   estop_topic              std_msgs/Bool (latched)     true while the e-stop is latched

#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "amphix_forge_bridge/protocol.hpp"
#include "amphix_forge_bridge/server.hpp"

namespace amphix_forge_bridge
{

namespace
{

using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

/// Robot-reported mode older than this is ignored and the bridge's own tracking is used.
constexpr auto kModeStale = 3s;
/// Joint values older than this are sent as null.
constexpr auto kJointsStale = 2s;
constexpr auto kBatteryStale = 10s;
constexpr auto kCpuTemperaturePeriod = 2s;
constexpr auto kTemperatureStale = 6s;

std::string hostName()
{
  char buf[256] = {};
  return gethostname(buf, sizeof(buf) - 1) == 0 ? std::string(buf) : std::string("robot");
}

std::string envOr(const char * name, const std::string & fallback)
{
  const char * value = std::getenv(name);
  return value && *value ? std::string(value) : fallback;
}

bool fresh(SteadyClock::time_point at, SteadyClock::duration max_age)
{
  return at != SteadyClock::time_point{} && SteadyClock::now() - at < max_age;
}

}  // namespace

class AmphixForgeBridge : public rclcpp::Node, public BridgeBackend
{
public:
  AmphixForgeBridge() : rclcpp::Node("amphix_forge_bridge")
  {
    const std::string host = hostName();
    info_.robot_id = declare_parameter<std::string>("robot_id", "");
    if (info_.robot_id.empty()) {
      info_.robot_id = host;
    }
    info_.name = declare_parameter<std::string>("robot_name", "");
    if (info_.name.empty()) {
      info_.name = "ASR-SDM (" + host + ")";
    }
    info_.model = declare_parameter<std::string>("robot_model", "ASR-SDM");
    for (auto & name : declare_parameter<std::vector<std::string>>(
           "joint_names", std::vector<std::string>{})) {
      if (!name.empty()) {
        whitelist_.push_back(std::move(name));
      }
    }
    const auto joint_state_topic =
      declare_parameter<std::string>("joint_state_topic", "/control/joint_states");
    const auto description_topic =
      declare_parameter<std::string>("robot_description_topic", "/robot_description");
    const auto battery_topic = declare_parameter<std::string>("battery_topic", "/battery_state");
    const auto temperature_topic = declare_parameter<std::string>("temperature_topic", "");
    const auto mode_topic = declare_parameter<std::string>("mode_topic", "/amphix_forge/mode");
    const auto command_topic =
      declare_parameter<std::string>("command_topic", "/amphix_forge/command");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/amphix_forge/estop");

    ServerConfig config;
    config.bind_address = declare_parameter<std::string>("bind_address", "0.0.0.0");
    config.port = static_cast<int>(declare_parameter<int64_t>("port", kDefaultPort));
    config.discovery_enabled = declare_parameter<bool>("discovery_enabled", true);
    config.discovery_port =
      static_cast<int>(declare_parameter<int64_t>("discovery_port", kDiscoveryPort));
    config.auth_token = declare_parameter<std::string>("auth_token", "");
    if (config.auth_token.empty()) {
      config.auth_token = envOr("AMPHIX_FORGE_TOKEN", "");
    }
    config.telemetry_rate = declare_parameter<double>("telemetry_rate", 20.0);
    info_.rate_hz = config.telemetry_rate;
    info_.temperature_label = temperature_topic.empty() ? "CPU temp" : "Temp";
    auth_ = !config.auth_token.empty();
    joint_names_ = whitelist_;

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    pub_command_ = create_publisher<std_msgs::msg::String>(command_topic, 10);
    pub_estop_ = create_publisher<std_msgs::msg::Bool>(estop_topic, latched);
    pub_estop_->publish(std_msgs::msg::Bool().set__data(false));

    // Best effort receives from both reliable and best-effort publishers.
    sub_joints_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointState(*msg); });
    if (!description_topic.empty()) {
      sub_description_ = create_subscription<std_msgs::msg::String>(
        description_topic, latched,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { onDescription(msg->data); });
    }
    if (!battery_topic.empty()) {
      sub_battery_ = create_subscription<sensor_msgs::msg::BatteryState>(
        battery_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {
          std::lock_guard lock(mutex_);
          battery_ = batteryPercent(msg->percentage);
          battery_at_ = SteadyClock::now();
        });
    }
    if (!temperature_topic.empty()) {
      sub_temperature_ = create_subscription<sensor_msgs::msg::Temperature>(
        temperature_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Temperature::ConstSharedPtr msg) {
          std::lock_guard lock(mutex_);
          temperature_ = std::isfinite(msg->temperature)
                           ? std::optional<double>(msg->temperature)
                           : std::nullopt;
          temperature_at_ = SteadyClock::now();
        });
    } else {
      timer_cpu_ = create_wall_timer(kCpuTemperaturePeriod, [this] { readCpu(); });
      readCpu();
    }
    if (!mode_topic.empty()) {
      sub_mode_ = create_subscription<std_msgs::msg::String>(
        mode_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr msg) { onMode(msg->data); });
    }

    server_ = std::make_unique<BridgeServer>(
      *this, config, [logger = get_logger()](LogLevel level, const std::string & text) {
        switch (level) {
          case LogLevel::Debug:
            RCLCPP_DEBUG(logger, "%s", text.c_str());
            break;
          case LogLevel::Info:
            RCLCPP_INFO(logger, "%s", text.c_str());
            break;
          case LogLevel::Warn:
            RCLCPP_WARN(logger, "%s", text.c_str());
            break;
        }
      });
    server_->start();
    RCLCPP_INFO(
      get_logger(), "\"%s\" (id %s): joints from %s, commands on %s", info_.name.c_str(),
      info_.robot_id.c_str(), joint_state_topic.c_str(), command_topic.c_str());
  }

  ~AmphixForgeBridge() override
  {
    // The network thread calls back into this node: stop it before members go away.
    if (server_) {
      server_->stop();
    }
  }

  // ------------------------------------------------------------ BridgeBackend (network thread)

  std::pair<std::uint64_t, Json::Value> descriptor() override
  {
    std::lock_guard lock(mutex_);
    return {version_, amphix_forge_bridge::descriptor(info_, joint_names_, urdf_)};
  }

  Json::Value telemetry() override
  {
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
    Json::Value frame(Json::objectValue);
    frame["t"] = static_cast<Json::Int64>(now_ms);
    std::lock_guard lock(mutex_);
    const bool joints_fresh = fresh(positions_at_, kJointsStale);
    Json::Value joints(Json::arrayValue);
    for (const auto & name : joint_names_) {
      const auto it = positions_.find(name);
      joints.append(
        joints_fresh && it != positions_.end()
          ? nullable(toDisplay(it->second, urdf_.find(name)))
          : Json::Value(Json::nullValue));
    }
    frame["joints"] = joints;
    frame["battery"] = nullable(fresh(battery_at_, kBatteryStale) ? battery_ : std::nullopt);
    frame["temperature"] =
      nullable(fresh(temperature_at_, kTemperatureStale) ? temperature_ : std::nullopt);
    frame["mode"] = currentMode();
    return frame;
  }

  std::pair<bool, std::string> command(const std::string & command) override
  {
    {
      std::lock_guard lock(mutex_);
      const auto outcome = applyCommand(currentMode(), command);
      if (outcome.error) {
        return {false, *outcome.error};
      }
      mode_ = outcome.mode;
    }
    pub_command_->publish(std_msgs::msg::String().set__data(command));
    if (command == "estop") {
      pub_estop_->publish(std_msgs::msg::Bool().set__data(true));
    } else if (command == "home") {
      pub_estop_->publish(std_msgs::msg::Bool().set__data(false));
    }
    RCLCPP_INFO(get_logger(), "command from AmphiX Forge: %s", command.c_str());
    return {true, {}};
  }

  Json::Value announce(int port) override
  {
    AnnounceInfo a;
    {
      std::lock_guard lock(mutex_);
      a.robot_id = info_.robot_id;
      a.name = info_.name;
      a.model = info_.model;
    }
    a.host = hostName();
    a.port = port;
    a.ros_distro = envOr("ROS_DISTRO", "");
    try {
      a.domain_id = std::stoi(envOr("ROS_DOMAIN_ID", "0"));
    } catch (const std::exception &) {
      a.domain_id = 0;
    }
    a.auth = auth_;
    return amphix_forge_bridge::announce(a);
  }

private:
  // ------------------------------------------------------------ ROS callbacks

  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    std::lock_guard lock(mutex_);
    const std::size_t n = std::min(msg.name.size(), msg.position.size());
    for (std::size_t i = 0; i < n; ++i) {
      positions_[msg.name[i]] = msg.position[i];
    }
    positions_at_ = SteadyClock::now();
    bool added = false;
    for (const auto & name : msg.name) {
      if (std::find(state_names_.begin(), state_names_.end(), name) == state_names_.end()) {
        state_names_.push_back(name);
        added = true;
      }
    }
    if (added) {
      refreshJoints();
    }
  }

  void onDescription(const std::string & urdf)
  {
    auto joints = parseUrdfJoints(urdf);
    if (joints.empty()) {
      RCLCPP_WARN(get_logger(), "robot_description has no movable joints or is not valid URDF");
    }
    std::lock_guard lock(mutex_);
    urdf_ = std::move(joints);
    ++version_;  // limits may have changed
    refreshJoints();
  }

  void onMode(const std::string & text)
  {
    std::string mode = text;
    mode.erase(0, mode.find_first_not_of(" \t\r\n"));
    mode.erase(mode.find_last_not_of(" \t\r\n") + 1);
    std::transform(mode.begin(), mode.end(), mode.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    if (!isMode(mode)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "ignoring unknown mode \"%s\"", text.c_str());
      return;
    }
    std::lock_guard lock(mutex_);
    robot_mode_ = mode;
    robot_mode_at_ = SteadyClock::now();
  }

  void readCpu()
  {
    const auto value = readCpuTemperature();
    std::lock_guard lock(mutex_);
    temperature_ = value;
    temperature_at_ = SteadyClock::now();
  }

  /// Recompute the joint list (caller holds the lock).
  void refreshJoints()
  {
    auto names = selectJoints(whitelist_, state_names_, urdf_);
    if (names != joint_names_) {
      joint_names_ = std::move(names);
      ++version_;
    }
  }

  /// Robot-reported mode while fresh, else the bridge's own tracking (caller holds the lock).
  std::string currentMode() const
  {
    return !robot_mode_.empty() && fresh(robot_mode_at_, kModeStale) ? robot_mode_ : mode_;
  }

  DescriptorInfo info_;
  bool auth_ = false;
  std::vector<std::string> whitelist_;

  std::mutex mutex_;
  UrdfJoints urdf_;
  std::vector<std::string> state_names_;
  std::vector<std::string> joint_names_;
  std::uint64_t version_ = 0;
  std::unordered_map<std::string, double> positions_;
  SteadyClock::time_point positions_at_{};
  std::optional<double> battery_;
  SteadyClock::time_point battery_at_{};
  std::optional<double> temperature_;
  SteadyClock::time_point temperature_at_{};
  std::string robot_mode_;
  SteadyClock::time_point robot_mode_at_{};
  std::string mode_ = "idle";

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_command_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_estop_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_description_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr sub_battery_;
  rclcpp::Subscription<sensor_msgs::msg::Temperature>::SharedPtr sub_temperature_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::TimerBase::SharedPtr timer_cpu_;
  std::unique_ptr<BridgeServer> server_;
};

}  // namespace amphix_forge_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<amphix_forge_bridge::AmphixForgeBridge>());
  } catch (const std::exception & err) {
    // Usually "address already in use": another bridge is running.
    std::cerr << "amphix_forge_bridge: " << err.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
