#include "amphix_forge_bridge/protocol.hpp"

#include <glob.h>
#include <json/reader.h>
#include <json/writer.h>
#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>

namespace amphix_forge_bridge
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

/// Copy of `value` with every non-finite number replaced by null.
Json::Value finite(const Json::Value & value)
{
  if (value.isDouble() && !std::isfinite(value.asDouble())) {
    return Json::Value(Json::nullValue);
  }
  if (value.isObject()) {
    Json::Value out(Json::objectValue);
    for (const auto & key : value.getMemberNames()) {
      out[key] = finite(value[key]);
    }
    return out;
  }
  if (value.isArray()) {
    Json::Value out(Json::arrayValue);
    for (const auto & item : value) {
      out.append(finite(item));
    }
    return out;
  }
  return value;
}

const Json::StreamWriterBuilder & writerBuilder()
{
  static const Json::StreamWriterBuilder builder = [] {
    Json::StreamWriterBuilder b;
    b["indentation"] = "";
    b["precision"] = 10;
    b["emitUTF8"] = true;
    return b;
  }();
  return builder;
}

double round3(double v) { return std::round(v * 1000.0) / 1000.0; }

std::string_view trim(std::string_view s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string_view::npos) {
    return {};
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

}  // namespace

bool isMode(std::string_view mode)
{
  return mode == "idle" || mode == "running" || mode == "homing" || mode == "estop";
}

std::string encode(const Json::Value & message)
{
  return Json::writeString(writerBuilder(), finite(message)) + "\n";
}

std::optional<Json::Value> decode(std::string_view line)
{
  line = trim(line);
  if (line.empty()) {
    return std::nullopt;
  }
  static const Json::CharReaderBuilder builder = [] {
    Json::CharReaderBuilder b;
    Json::CharReaderBuilder::strictMode(&b.settings_);
    b["rejectDupKeys"] = false;
    return b;
  }();
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value root;
  std::string errors;
  if (!reader->parse(line.data(), line.data() + line.size(), &root, &errors) || !root.isObject()) {
    return std::nullopt;
  }
  return root;
}

// ------------------------------------------------------------------ discovery

bool isDiscover(std::string_view datagram)
{
  const auto message = decode(datagram);
  return message && (*message)["amphix"].isString() &&
         (*message)["amphix"].asString() == "discover";
}

Json::Value announce(const AnnounceInfo & info)
{
  Json::Value m(Json::objectValue);
  m["amphix"] = "announce";
  m["v"] = kProtocolVersion;
  m["id"] = info.robot_id;
  m["name"] = info.name;
  m["model"] = info.model;
  m["host"] = info.host;
  m["port"] = info.port;
  m["ros_distro"] = info.ros_distro;
  m["domain_id"] = info.domain_id;
  m["auth"] = info.auth;
  return m;
}

// ------------------------------------------------------------------ joints

const JointInfo * UrdfJoints::find(const std::string & name) const
{
  const auto it = info.find(name);
  return it == info.end() ? nullptr : &it->second;
}

UrdfJoints parseUrdfJoints(const std::string & urdf)
{
  UrdfJoints joints;
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf.c_str(), urdf.size()) != tinyxml2::XML_SUCCESS) {
    return joints;
  }
  const auto * robot = doc.RootElement();
  if (!robot) {
    return joints;
  }
  for (const auto * joint = robot->FirstChildElement("joint"); joint;
       joint = joint->NextSiblingElement("joint")) {
    const char * name = joint->Attribute("name");
    const char * type_attr = joint->Attribute("type");
    const std::string type = type_attr ? type_attr : "other";
    if (!name || !*name || type == "fixed" || type == "floating" || type == "planar") {
      continue;
    }
    JointInfo info;
    info.type = type == "revolute"     ? JointType::Revolute
                : type == "continuous" ? JointType::Continuous
                : type == "prismatic"  ? JointType::Prismatic
                                       : JointType::Other;
    const auto * limit = joint->FirstChildElement("limit");
    if ((info.type == JointType::Revolute || info.type == JointType::Prismatic) && limit) {
      double lower = std::nan("");
      double upper = std::nan("");
      limit->QueryDoubleAttribute("lower", &lower);
      limit->QueryDoubleAttribute("upper", &upper);
      if (std::isfinite(lower) && std::isfinite(upper) && upper > lower) {
        const double scale = info.type == JointType::Prismatic ? 1000.0 : 180.0 / kPi;
        info.limits = {round3(lower * scale), round3(upper * scale)};
      }
    }
    if (!joints.info.count(name)) {
      joints.order.emplace_back(name);
    }
    joints.info[name] = info;
  }
  return joints;
}

double toDisplay(double value, const JointInfo * info)
{
  if (!std::isfinite(value)) {
    return std::nan("");
  }
  const JointType type = info ? info->type : JointType::Revolute;
  if (type == JointType::Prismatic) {
    return value * 1000.0;
  }
  double deg = value * 180.0 / kPi;
  if (type == JointType::Continuous) {
    deg -= 360.0 * std::floor((deg + 180.0) / 360.0);
  }
  return deg;
}

std::vector<std::string> selectJoints(
  const std::vector<std::string> & whitelist, const std::vector<std::string> & state_names,
  const UrdfJoints & urdf)
{
  if (!whitelist.empty()) {
    return whitelist;
  }
  if (!state_names.empty()) {
    return state_names;
  }
  return urdf.order;
}

Json::Value descriptor(
  const DescriptorInfo & info, const std::vector<std::string> & joint_names,
  const UrdfJoints & urdf)
{
  Json::Value d(Json::objectValue);
  d["id"] = info.robot_id;
  d["name"] = info.name;
  d["model"] = info.model;
  Json::Value names(Json::arrayValue);
  Json::Value limits(Json::arrayValue);
  for (const auto & name : joint_names) {
    names.append(name);
    const JointInfo * joint = urdf.find(name);
    Json::Value pair(Json::arrayValue);
    pair.append(joint ? joint->limits.first : kDefaultLimitMin);
    pair.append(joint ? joint->limits.second : kDefaultLimitMax);
    limits.append(pair);
  }
  d["joint_names"] = names;
  d["joint_limits"] = limits;
  d["rate_hz"] = info.rate_hz;
  d["temperature_label"] = info.temperature_label;
  return d;
}

// ------------------------------------------------------------------ mode

CommandOutcome applyCommand(const std::string & mode, const std::string & command)
{
  if (command == "estop") {
    return {"estop", std::nullopt};
  }
  if (command == "stop") {
    return {mode == "estop" ? mode : "idle", std::nullopt};
  }
  if (command == "home") {
    return {"homing", std::nullopt};
  }
  if (command == "run") {
    if (mode == "estop") {
      return {mode, "E-stop is latched. Home the robot first."};
    }
    return {"running", std::nullopt};
  }
  return {mode, "Unknown command \"" + command + "\""};
}

// ------------------------------------------------------------------ host

std::optional<double> readCpuTemperature(const std::string & pattern)
{
  glob_t matches{};
  if (glob(pattern.c_str(), 0, nullptr, &matches) != 0) {
    globfree(&matches);
    return std::nullopt;
  }
  std::optional<double> best;
  for (std::size_t i = 0; i < matches.gl_pathc; ++i) {
    std::ifstream file(matches.gl_pathv[i]);
    long milli = 0;
    if (!(file >> milli)) {
      continue;
    }
    const double value = static_cast<double>(milli) / 1000.0;
    if (value > -40.0 && value < 150.0 && (!best || value > *best)) {
      best = value;
    }
  }
  globfree(&matches);
  return best;
}

std::optional<double> batteryPercent(double percentage)
{
  if (!std::isfinite(percentage)) {
    return std::nullopt;
  }
  return std::clamp(percentage * 100.0, 0.0, 100.0);
}

Json::Value nullable(std::optional<double> value)
{
  return value && std::isfinite(*value) ? Json::Value(*value) : Json::Value(Json::nullValue);
}

bool constantTimeEquals(std::string_view a, std::string_view b)
{
  unsigned char diff = a.size() == b.size() ? 0 : 1;
  const std::size_t n = std::max(a.size(), b.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto x = static_cast<unsigned char>(i < a.size() ? a[i] : 0);
    const auto y = static_cast<unsigned char>(i < b.size() ? b[i] : 0);
    diff |= x ^ y;
  }
  return diff == 0;
}

}  // namespace amphix_forge_bridge
