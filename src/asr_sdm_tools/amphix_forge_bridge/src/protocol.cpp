#include "amphix_forge_bridge/protocol.hpp"

#include <glob.h>
#include <json/reader.h>
#include <json/writer.h>
#include <tinyxml2.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iterator>
#include <fstream>
#include <memory>
#include <sstream>
#include <unordered_set>

namespace amphix::forge_bridge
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
  return Json::writeString(writerBuilder(), finite(message));
}

std::optional<Json::Value> decode(std::string_view text)
{
  const std::string_view line = trim(text);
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

// ------------------------------------------------------------------ topics

bool isTopicLevel(std::string_view level)
{
  if (level.empty() || level.size() > 64) {
    return false;
  }
  return std::all_of(level.begin(), level.end(), [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-';
  });
}

bool isValidPrefix(std::string_view prefix)
{
  if (prefix.empty() || prefix.size() > 128) {
    return false;
  }
  std::size_t start = 0;
  while (true) {
    const auto slash = prefix.find('/', start);
    if (!isTopicLevel(prefix.substr(start, slash - start))) {
      return false;
    }
    if (slash == std::string_view::npos) {
      return true;
    }
    start = slash + 1;
  }
}

std::string sanitizeTopicLevel(std::string_view value)
{
  std::string out;
  for (char c : value.substr(0, 64)) {
    const bool ok = std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-';
    out.push_back(ok ? c : '-');
  }
  return out.empty() ? "robot" : out;
}

Topics robotTopics(const std::string & prefix, const std::string & robot_id)
{
  const std::string base = prefix + "/robots/" + robot_id + "/";
  return {base + "info",    base + "status",         base + "state",      base + "telemetry",
          base + "cloud",   base + "objects",        base + "watch",      base + "command",
          base + "result/", base + "model/manifest", base + "model/blob/", base + "image"};
}

// ------------------------------------------------------------------ broker

std::optional<BrokerAddress> parseBrokerUrl(std::string_view url)
{
  url = trim(url);
  BrokerAddress address;
  const auto scheme_end = url.find("://");
  if (scheme_end != std::string_view::npos) {
    std::string scheme(url.substr(0, scheme_end));
    std::transform(scheme.begin(), scheme.end(), scheme.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    if (scheme == "mqtts" || scheme == "ssl" || scheme == "tls") {
      address.tls = true;
    } else if (scheme != "mqtt" && scheme != "tcp") {
      return std::nullopt;
    }
    url.remove_prefix(scheme_end + 3);
  }
  if (const auto slash = url.find('/'); slash != std::string_view::npos) {
    if (url.substr(slash) != "/") {
      return std::nullopt;  // paths only make sense for WebSockets
    }
    url = url.substr(0, slash);
  }
  if (url.find('@') != std::string_view::npos) {
    return std::nullopt;  // credentials belong in broker_username / broker_password
  }
  std::string_view host = url;
  std::string_view port;
  if (!url.empty() && url.front() == '[') {
    const auto close = url.find(']');
    if (close == std::string_view::npos) {
      return std::nullopt;
    }
    host = url.substr(1, close - 1);
    const auto rest = url.substr(close + 1);
    if (!rest.empty()) {
      if (rest.front() != ':') {
        return std::nullopt;
      }
      port = rest.substr(1);
    }
  } else if (const auto colon = url.rfind(':'); colon != std::string_view::npos) {
    host = url.substr(0, colon);
    port = url.substr(colon + 1);
  }
  if (host.empty()) {
    return std::nullopt;
  }
  address.host = std::string(host);
  address.port = address.tls ? kDefaultMqttsPort : kDefaultMqttPort;
  if (!port.empty()) {
    if (port.size() > 5 || !std::all_of(port.begin(), port.end(), [](char c) {
          return std::isdigit(static_cast<unsigned char>(c));
        })) {
      return std::nullopt;
    }
    address.port = std::stoi(std::string(port));
    if (address.port < 1 || address.port > 65535) {
      return std::nullopt;
    }
  }
  return address;
}

std::string formatBrokerUrl(const BrokerAddress & address)
{
  const bool v6 = address.host.find(':') != std::string::npos;
  return std::string(address.tls ? "mqtts://" : "mqtt://") + (v6 ? "[" : "") + address.host +
         (v6 ? "]" : "") + ":" + std::to_string(address.port);
}

bool isLocalHost(std::string_view host)
{
  return host == "localhost" || host == "::1" || host.rfind("127.", 0) == 0;
}

// ------------------------------------------------------------------ messages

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
  m["ros_distro"] = info.ros_distro;
  m["domain_id"] = info.domain_id;
  m["broker_url"] = info.broker_url;
  m["broker_port"] = info.broker_port;
  m["topic_prefix"] = info.topic_prefix;
  return m;
}

Json::Value statusMessage(bool online, std::int64_t t_ms)
{
  Json::Value m(Json::objectValue);
  m["online"] = online;
  m["t"] = static_cast<Json::Int64>(t_ms);
  return m;
}

Json::Value stateMessage(const StateSnapshot & state, std::int64_t t_ms)
{
  Json::Value m(Json::objectValue);
  m["mode"] = state.mode;
  m["battery"] = nullable(state.battery);
  m["temperature"] = nullable(state.temperature);
  m["t"] = static_cast<Json::Int64>(t_ms);
  return m;
}

namespace
{

bool movedBy(const std::optional<double> & a, const std::optional<double> & b, double step)
{
  if (a.has_value() != b.has_value()) {
    return true;
  }
  return a && std::abs(*a - *b) >= step;
}

}  // namespace

bool stateChanged(const StateSnapshot & before, const StateSnapshot & after)
{
  return before.mode != after.mode || movedBy(before.battery, after.battery, 1.0) ||
         movedBy(before.temperature, after.temperature, 1.0);
}

std::optional<CommandRequest> parseCommand(std::string_view payload, const Topics & topics)
{
  const auto message = decode(payload);
  if (!message) {
    return std::nullopt;
  }
  const Json::Value & command = (*message)["command"];
  const Json::Value & reply_to = (*message)["reply_to"];
  if (!command.isObject() || !command["type"].isString() || !reply_to.isString()) {
    return std::nullopt;
  }
  CommandRequest request;
  request.id = message->get("id", Json::Value(Json::nullValue));
  request.reply_to = reply_to.asString();
  request.type = command["type"].asString();
  const auto & prefix = topics.result_prefix;
  if (request.reply_to.rfind(prefix, 0) != 0 ||
      !isTopicLevel(std::string_view(request.reply_to).substr(prefix.size()))) {
    return std::nullopt;
  }
  return request;
}

WatchRequest parseWatch(std::string_view payload)
{
  WatchRequest request;
  const auto message = decode(payload);
  if (!message) {
    return request;
  }
  const Json::Value & client = (*message)["client"];
  if (client.isString() && isTopicLevel(client.asString())) {
    request.client = client.asString();
  }
  const Json::Value & images = (*message)["images"];
  if (!images.isArray()) {
    return request;
  }
  for (const auto & image : images) {
    if (request.images.size() >= kMaxWatchedImages) {
      break;
    }
    if (image.isString() && isRosTopic(image.asString())) {
      request.images.push_back(image.asString());
    }
  }
  return request;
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
  d["host"] = info.host;
  d["ros_distro"] = info.ros_distro;
  d["domain_id"] = info.domain_id;
  d["v"] = kProtocolVersion;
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

// ------------------------------------------------------------------ point cloud

namespace
{

void putU16(std::string & out, std::size_t at, std::uint16_t v)
{
  out[at] = static_cast<char>(v & 0xff);
  out[at + 1] = static_cast<char>(v >> 8);
}

void putU32(std::string & out, std::size_t at, std::uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    out[at + i] = static_cast<char>((v >> (8 * i)) & 0xff);
  }
}

void putU64(std::string & out, std::size_t at, std::uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    out[at + i] = static_cast<char>((v >> (8 * i)) & 0xff);
  }
}

void putF32(std::string & out, std::size_t at, float v)
{
  std::uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof bits);
  putU32(out, at, bits);
}

void putF64(std::string & out, std::size_t at, double v)
{
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof bits);
  putU64(out, at, bits);
}

/// Voxel cell of a coordinate, packed three to an int64 (21 bits each).
std::int64_t voxelKey(double x, double y, double z, double voxel)
{
  constexpr std::int64_t kMask = (1 << 21) - 1;
  const auto cell = [&](double v) {
    return static_cast<std::int64_t>(std::floor(v / voxel)) & kMask;
  };
  return (cell(x) << 42) | (cell(y) << 21) | cell(z);
}

}  // namespace

std::vector<std::int16_t> filterCloud(const std::vector<Point3> & points, const CloudFilter & filter)
{
  const double range = std::clamp(filter.range, 0.0, kMaxCloudRange);
  const double r2 = range * range;
  const bool voxelize = filter.voxel > 0;
  std::unordered_set<std::int64_t> seen;
  std::vector<Point3> kept;
  kept.reserve(std::min<std::size_t>(points.size(), 1 << 16));
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const double d2 = double(p.x) * p.x + double(p.y) * p.y + double(p.z) * p.z;
    if (d2 > r2) {
      continue;
    }
    if (voxelize && !seen.insert(voxelKey(p.x, p.y, p.z, filter.voxel)).second) {
      continue;
    }
    kept.push_back(p);
  }
  const std::size_t max_points = std::max<std::size_t>(filter.max_points, 1);
  const std::size_t step = (kept.size() + max_points - 1) / max_points;
  std::vector<std::int16_t> xyz;
  xyz.reserve((kept.size() / std::max<std::size_t>(step, 1) + 1) * 3);
  const auto quantize = [](float v) {
    return static_cast<std::int16_t>(std::clamp(std::lround(v / kCloudScale), -32767L, 32767L));
  };
  for (std::size_t i = 0; i < kept.size(); i += std::max<std::size_t>(step, 1)) {
    xyz.push_back(quantize(kept[i].x));
    xyz.push_back(quantize(kept[i].y));
    xyz.push_back(quantize(kept[i].z));
  }
  return xyz;
}

std::string encodeCloud(
  std::int64_t t_ms, double scale, double range, const std::vector<std::int16_t> & xyz)
{
  const std::size_t count = xyz.size() / 3;
  std::string out(kCloudHeaderBytes + count * 6, '\0');
  out.replace(0, 4, "AXPC");
  out[4] = static_cast<char>(kCloudVersion);
  putF64(out, 8, static_cast<double>(t_ms));
  putF32(out, 16, static_cast<float>(scale));
  putF32(out, 20, static_cast<float>(range));
  putU32(out, 24, static_cast<std::uint32_t>(count));
  for (std::size_t i = 0; i < count * 3; ++i) {
    const auto v = static_cast<std::uint16_t>(xyz[i]);
    out[kCloudHeaderBytes + 2 * i] = static_cast<char>(v & 0xff);
    out[kCloudHeaderBytes + 2 * i + 1] = static_cast<char>(v >> 8);
  }
  return out;
}

// ------------------------------------------------------------------ objects

std::string objectLabel(int label)
{
  static const char * const kNames[] = {
    "unknown", "car",    "truck",  "bus",    "trailer",       "motorcycle",
    "bicycle", "pedestrian", "animal", "hazard", "over_drivable", "under_drivable"};
  return label >= 0 && label < static_cast<int>(std::size(kNames)) ? kNames[label] : "unknown";
}

std::string shapeName(int type)
{
  switch (type) {
    case 1:
      return "cylinder";
    case 2:
      return "polygon";
    default:
      return "box";
  }
}

double yawOf(double qx, double qy, double qz, double qw)
{
  return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

std::string uuidHex(const std::uint8_t * uuid)
{
  static const char kHex[] = "0123456789abcdef";
  std::string out(32, '0');
  for (int i = 0; i < 16; ++i) {
    out[2 * i] = kHex[uuid[i] >> 4];
    out[2 * i + 1] = kHex[uuid[i] & 0xf];
  }
  return out;
}

std::pair<double, double> footprintSize(const std::vector<std::pair<double, double>> & points)
{
  if (points.empty()) {
    return {0.0, 0.0};
  }
  double x0 = points[0].first, x1 = x0, y0 = points[0].second, y1 = y0;
  for (const auto & [x, y] : points) {
    x0 = std::min(x0, x);
    x1 = std::max(x1, x);
    y0 = std::min(y0, y);
    y1 = std::max(y1, y);
  }
  return {x1 - x0, y1 - y0};
}

Json::Value objectsMessage(
  std::int64_t t_ms, const std::string & frame, std::vector<ObjectInfo> objects)
{
  std::sort(objects.begin(), objects.end(), [](const ObjectInfo & a, const ObjectInfo & b) {
    return std::hypot(a.x, a.y, a.z) < std::hypot(b.x, b.y, b.z);
  });
  Json::Value list(Json::arrayValue);
  for (const auto & o : objects) {
    Json::Value m(Json::objectValue);
    if (!o.id.empty()) {
      m["id"] = o.id;
    }
    m["label"] = o.label.empty() ? "unknown" : o.label;
    m["confidence"] = round3(std::clamp(o.confidence, 0.0, 1.0));
    m["x"] = round3(o.x);
    m["y"] = round3(o.y);
    m["z"] = round3(o.z);
    m["yaw"] = round3(o.yaw);
    Json::Value size(Json::arrayValue);
    size.append(round3(o.length));
    size.append(round3(o.width));
    size.append(round3(o.height));
    m["size"] = size;
    m["shape"] = o.shape;
    if (o.speed) {
      m["speed"] = round3(*o.speed);
    }
    list.append(m);
  }
  Json::Value message(Json::objectValue);
  message["t"] = static_cast<Json::Int64>(t_ms);
  message["frame"] = frame;
  message["objects"] = list;
  return message;
}

// ------------------------------------------------------------------ images

std::string encodeImage(std::int64_t t_ms, const ImagePayload & image)
{
  const std::string encoding = image.encoding.substr(0, 0xffff);
  std::string out(kImageHeaderBytes, '\0');
  out.reserve(kImageHeaderBytes + encoding.size() + image.data.size());
  out.replace(0, 4, "AXIM");
  out[4] = static_cast<char>(kImageVersion);
  out[5] = static_cast<char>(image.format);
  putU16(out, 6, static_cast<std::uint16_t>(encoding.size()));
  putF64(out, 8, static_cast<double>(t_ms));
  putU32(out, 16, image.width);
  putU32(out, 20, image.height);
  out += encoding;
  out += image.data;
  return out;
}

Json::Value imageTopicsMessage(const std::vector<ImageTopic> & topics)
{
  Json::Value list(Json::arrayValue);
  for (const auto & topic : topics) {
    Json::Value m(Json::objectValue);
    m["topic"] = topic.topic;
    m["type"] = topic.compressed ? "compressed" : "raw";
    list.append(m);
  }
  return list;
}

bool isRosTopic(std::string_view name)
{
  if (name.size() < 2 || name.size() > 256 || name.front() != '/' || name.back() == '/' ||
      name.find("//") != std::string_view::npos) {
    return false;
  }
  return std::all_of(name.begin(), name.end(), [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '/';
  });
}

Json::Value nullable(std::optional<double> value)
{
  return value && std::isfinite(*value) ? Json::Value(*value) : Json::Value(Json::nullValue);
}

}  // namespace amphix::forge_bridge
