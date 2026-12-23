#include "amphix_forge_bridge/robot_model.hpp"

#include <openssl/evp.h>
#include <tinyxml2.h>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "amphix_forge_bridge/protocol.hpp"

namespace amphix::forge_bridge
{

namespace
{

constexpr std::string_view kPackageScheme = "package://";
constexpr std::string_view kFileScheme = "file://";
/// Sanity bound on `parts` of a manifest read back from the broker.
constexpr std::size_t kMaxParts = 100000;

bool startsWith(std::string_view text, std::string_view prefix)
{
  return text.substr(0, prefix.size()) == prefix;
}

std::string_view trim(std::string_view s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string_view::npos) {
    return {};
  }
  return s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

/// Lower-case extension including the dot.
std::string extensionOf(const std::string & uri)
{
  std::string ext = std::filesystem::path(uri).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return ext;
}

/// Only what the app can draw is ever read and sent, whatever the URDF points at.
bool supported(const std::string & uri)
{
  static const std::set<std::string> extensions = {".obj", ".mtl",  ".stl",
                                                   ".png", ".jpg", ".jpeg"};
  return extensions.count(extensionOf(uri)) > 0;
}

bool isSha256(const std::string & text)
{
  return text.size() == 64 && std::all_of(text.begin(), text.end(), [](char c) {
           return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
         });
}

/// "package://pkg/a/../b.obj" -> "package://pkg/b.obj"; nullopt for anything that is neither
/// package:// nor file://, or that points outside the package.
std::optional<std::string> normalizeUri(std::string_view uri)
{
  uri = trim(uri);
  if (startsWith(uri, kPackageScheme)) {
    const auto rest = uri.substr(kPackageScheme.size());
    const auto slash = rest.find('/');
    if (slash == std::string_view::npos || slash == 0) {
      return std::nullopt;
    }
    const auto path = normalizeRelative(rest.substr(slash + 1));
    if (!path) {
      return std::nullopt;
    }
    return std::string(kPackageScheme) + std::string(rest.substr(0, slash)) + "/" + *path;
  }
  if (startsWith(uri, kFileScheme) && uri.size() > kFileScheme.size() &&
      uri[kFileScheme.size()] == '/') {
    const auto path = normalizeRelative(uri.substr(kFileScheme.size() + 1));
    return path ? std::optional(std::string(kFileScheme) + "/" + *path) : std::nullopt;
  }
  return std::nullopt;
}

/// Path on disk of a normalised URI. Symlinks are followed as they are: with
/// `colcon build --symlink-install` installed meshes are links into the build tree.
std::optional<std::string> pathOf(const std::string & uri, const PackageResolver & resolve)
{
  if (startsWith(uri, kFileScheme)) {
    return uri.substr(kFileScheme.size());
  }
  const std::string rest = uri.substr(kPackageScheme.size());
  const auto slash = rest.find('/');
  const auto share = resolve ? resolve(rest.substr(0, slash)) : std::nullopt;
  return share ? std::optional(*share + rest.substr(slash)) : std::nullopt;
}

std::optional<std::string> readFile(const std::string & path, std::size_t max_bytes)
{
  std::error_code error;
  if (!std::filesystem::is_regular_file(path, error)) {
    return std::nullopt;
  }
  const auto size = std::filesystem::file_size(path, error);
  if (error || size > max_bytes) {
    return std::nullopt;
  }
  std::ifstream file(path, std::ios::binary);
  std::string data(static_cast<std::size_t>(size), '\0');
  if (!file.read(data.data(), static_cast<std::streamsize>(size))) {
    return std::nullopt;
  }
  return data;
}

/// File names a mesh or material file refers to, relative to itself.
std::vector<std::string> referencesOf(const std::string & uri, const std::string & data)
{
  const std::string ext = extensionOf(uri);
  std::vector<std::string> references;
  if (ext != ".obj" && ext != ".mtl") {
    return references;
  }
  std::size_t start = 0;
  while (start < data.size()) {
    auto end = data.find('\n', start);
    end = end == std::string::npos ? data.size() : end;
    const auto line = trim(std::string_view(data).substr(start, end - start));
    start = end + 1;
    const auto space = line.find_first_of(" \t");
    if (space == std::string_view::npos) {
      continue;
    }
    const auto keyword = line.substr(0, space);
    auto value = trim(line.substr(space));
    if (ext == ".obj") {
      if (keyword == "mtllib") {
        references.emplace_back(value);
      }
    } else if (startsWith(keyword, "map_") || keyword == "bump" || keyword == "disp" ||
               keyword == "norm") {
      // Options such as `-s 1 1 1` come before the file name.
      if (startsWith(value, "-")) {
        value = value.substr(value.find_last_of(" \t") + 1);
      }
      references.emplace_back(value);
    }
  }
  return references;
}

void collectMaterial(const tinyxml2::XMLElement * parent, std::vector<std::string> & uris)
{
  for (const auto * material = parent->FirstChildElement("material"); material;
       material = material->NextSiblingElement("material")) {
    const auto * texture = material->FirstChildElement("texture");
    const char * file = texture ? texture->Attribute("filename") : nullptr;
    if (file && *file) {
      uris.emplace_back(file);
    }
  }
}

}  // namespace

std::string sha256Hex(std::string_view data)
{
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  if (EVP_Digest(data.data(), data.size(), digest.data(), &length, EVP_sha256(), nullptr) != 1) {
    throw std::runtime_error("SHA-256 failed");
  }
  static const char * hex = "0123456789abcdef";
  std::string out;
  for (unsigned int i = 0; i < length; ++i) {
    out.push_back(hex[digest[i] >> 4]);
    out.push_back(hex[digest[i] & 15]);
  }
  return out;
}

std::string gzip(std::string_view data)
{
  if (data.size() > std::numeric_limits<uInt>::max()) {
    throw std::runtime_error("too large to compress");
  }
  z_stream stream{};
  // 15 + 16: a gzip (not zlib) header; without deflateSetHeader it carries no time stamp.
  if (deflateInit2(&stream, 6, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
    throw std::runtime_error("deflateInit2 failed");
  }
  std::string out(deflateBound(&stream, static_cast<uLong>(data.size())), '\0');
  stream.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(data.data()));
  stream.avail_in = static_cast<uInt>(data.size());
  stream.next_out = reinterpret_cast<Bytef *>(out.data());
  stream.avail_out = static_cast<uInt>(out.size());
  const int rc = deflate(&stream, Z_FINISH);
  out.resize(stream.total_out);
  deflateEnd(&stream);
  if (rc != Z_STREAM_END) {
    throw std::runtime_error("deflate failed");
  }
  return out;
}

std::vector<std::string> urdfAssetUris(const std::string & urdf)
{
  std::vector<std::string> found;
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf.c_str(), urdf.size()) != tinyxml2::XML_SUCCESS || !doc.RootElement()) {
    return found;
  }
  const auto * robot = doc.RootElement();
  collectMaterial(robot, found);
  for (const auto * link = robot->FirstChildElement("link"); link;
       link = link->NextSiblingElement("link")) {
    for (const auto * visual = link->FirstChildElement("visual"); visual;
         visual = visual->NextSiblingElement("visual")) {
      collectMaterial(visual, found);
      const auto * geometry = visual->FirstChildElement("geometry");
      const auto * mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
      const char * file = mesh ? mesh->Attribute("filename") : nullptr;
      if (file && *file) {
        found.emplace_back(file);
      }
    }
  }
  std::vector<std::string> unique;
  std::set<std::string> seen;
  for (auto & uri : found) {
    if (seen.insert(uri).second) {
      unique.push_back(std::move(uri));
    }
  }
  return unique;
}

std::optional<std::string> normalizeRelative(std::string_view path)
{
  std::vector<std::string_view> levels;
  std::size_t start = 0;
  while (start <= path.size()) {
    auto end = path.find('/', start);
    end = end == std::string_view::npos ? path.size() : end;
    const auto level = path.substr(start, end - start);
    start = end + 1;
    if (level.empty() || level == ".") {
      continue;
    }
    if (level == "..") {
      if (levels.empty()) {
        return std::nullopt;
      }
      levels.pop_back();
    } else {
      levels.push_back(level);
    }
  }
  if (levels.empty()) {
    return std::nullopt;
  }
  std::string out;
  for (const auto level : levels) {
    out.append(out.empty() ? "" : "/").append(level);
  }
  return out;
}

std::optional<std::string> siblingUri(const std::string & uri, std::string_view reference)
{
  reference = trim(reference);
  const bool in_package = startsWith(uri, kPackageScheme);
  if (reference.empty() || reference.front() == '/' ||
      reference.find("://") != std::string_view::npos ||
      (!in_package && !startsWith(uri, kFileScheme))) {
    return std::nullopt;
  }
  return normalizeUri(uri.substr(0, uri.rfind('/') + 1) + std::string(reference));
}

std::optional<RobotModel> buildRobotModel(
  const std::string & urdf, const std::string & frame, const PackageResolver & resolve,
  const ModelLimits & limits, const std::function<bool()> & cancelled)
{
  {
    tinyxml2::XMLDocument doc;
    if (doc.Parse(urdf.c_str(), urdf.size()) != tinyxml2::XML_SUCCESS || !doc.RootElement() ||
        std::string_view(doc.RootElement()->Name()) != "robot") {
      return std::nullopt;
    }
  }
  RobotModel model;
  model.frame = frame;
  std::size_t total = 0;
  const auto add = [&](const std::string & data) {
    const std::string sha = sha256Hex(data);
    if (!model.blobs.count(sha)) {
      model.blobs[sha] = ModelBlob{sha, data.size(), gzip(data)};
      total += data.size();
    }
    return sha;
  };
  model.urdf_sha256 = add(urdf);

  std::set<std::string> seen;
  std::deque<std::string> queue;
  const auto enqueue = [&](const std::optional<std::string> & uri, const std::string & as_written) {
    const std::string & key = uri ? *uri : as_written;
    if (!seen.insert(key).second) {
      return;
    }
    if (uri && supported(*uri)) {
      queue.push_back(*uri);
    } else {
      model.missing.push_back(key);
    }
  };
  for (const auto & uri : urdfAssetUris(urdf)) {
    enqueue(normalizeUri(uri), uri);
  }
  while (!queue.empty()) {
    if (cancelled && cancelled()) {
      return std::nullopt;
    }
    const std::string uri = queue.front();
    queue.pop_front();
    const auto path = pathOf(uri, resolve);
    const std::size_t room = limits.max_total_bytes > total ? limits.max_total_bytes - total : 0;
    const auto data =
      path ? readFile(*path, std::min(limits.max_file_bytes, room)) : std::nullopt;
    if (!data) {
      model.missing.push_back(uri);
      continue;
    }
    model.files[uri] = add(*data);
    for (const auto & reference : referencesOf(uri, *data)) {
      enqueue(siblingUri(uri, reference), uri + " -> " + reference);
    }
  }

  std::ostringstream identity;
  identity << kModelVersion << '\n' << model.frame << '\n' << model.urdf_sha256 << '\n';
  for (const auto & [uri, sha] : model.files) {
    identity << uri << '\n' << sha << '\n';
  }
  model.revision = sha256Hex(identity.str());
  return model;
}

Json::Value manifestMessage(const RobotModel & model)
{
  Json::Value m(Json::objectValue);
  m["v"] = kModelVersion;
  m["rev"] = model.revision;
  m["frame"] = model.frame;
  m["urdf"] = model.urdf_sha256;
  Json::Value files(Json::arrayValue);
  for (const auto & [uri, sha] : model.files) {
    Json::Value file(Json::objectValue);
    file["uri"] = uri;
    file["sha256"] = sha;
    files.append(file);
  }
  m["files"] = files;
  Json::Value blobs(Json::arrayValue);
  for (const auto & [sha, blob] : model.blobs) {
    Json::Value entry(Json::objectValue);
    entry["sha256"] = sha;
    entry["size"] = static_cast<Json::UInt64>(blob.size);
    entry["gzip"] = static_cast<Json::UInt64>(blob.gzip.size());
    entry["parts"] = static_cast<Json::UInt64>(blob.parts());
    blobs.append(entry);
  }
  m["blobs"] = blobs;
  Json::Value missing(Json::arrayValue);
  for (const auto & uri : model.missing) {
    missing.append(uri);
  }
  m["missing"] = missing;
  return m;
}

std::optional<ManifestSummary> parseManifest(std::string_view payload)
{
  const auto message = decode(payload);
  if (!message || !(*message)["rev"].isString() || !(*message)["blobs"].isArray()) {
    return std::nullopt;
  }
  ManifestSummary summary;
  summary.revision = (*message)["rev"].asString();
  for (const auto & blob : (*message)["blobs"]) {
    if (!blob.isObject() || !blob["sha256"].isString() || !blob["parts"].isUInt()) {
      return std::nullopt;
    }
    const std::string sha = blob["sha256"].asString();
    const std::size_t parts = blob["parts"].asUInt();
    // These become topic names to clear: accept only what this bridge writes.
    if (!isSha256(sha) || parts > kMaxParts) {
      return std::nullopt;
    }
    summary.blobs[sha] = parts;
  }
  return summary;
}

}  // namespace amphix::forge_bridge
