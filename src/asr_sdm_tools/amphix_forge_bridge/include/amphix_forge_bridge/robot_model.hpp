#pragma once

/// The robot's 3D model for the app: the URDF and the mesh files its visuals use, packed for MQTT.
/// Pure helpers (no ROS / MQTT dependency, unit tested); ModelPublisher puts them on the broker.
/// See protocol.hpp for the topic layout.

#include <json/value.h>

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace amphix::forge_bridge
{

constexpr int kModelVersion = 1;
/// A blob is sent in messages of at most this size: other traffic (telemetry, command replies)
/// gets in between on a slow uplink, and brokers with a small packet limit accept it.
constexpr std::size_t kModelChunkBytes = 100 * 1024;

struct ModelLimits
{
  /// Files larger than this, or past the total, are left out (and reported as missing).
  std::size_t max_file_bytes = 64 * 1024 * 1024;
  std::size_t max_total_bytes = 256 * 1024 * 1024;
};

/// Share directory of a ROS package, or nullopt when it is not installed.
using PackageResolver = std::function<std::optional<std::string>(const std::string & package)>;

/// One distinct file content, addressed by the SHA-256 of its uncompressed bytes.
struct ModelBlob
{
  std::string sha256;
  /// Uncompressed size.
  std::size_t size = 0;
  /// The content, gzip-compressed.
  std::string gzip;

  std::size_t parts() const { return (gzip.size() + kModelChunkBytes - 1) / kModelChunkBytes; }
  std::string_view part(std::size_t index) const
  {
    return std::string_view(gzip).substr(index * kModelChunkBytes, kModelChunkBytes);
  }
};

struct RobotModel
{
  /// Changes with the URDF, any file, or the frame.
  std::string revision;
  /// The frame the app's 3D view is centred on (the bridge's base_frame).
  std::string frame;
  /// SHA-256 of the URDF, which is one of `blobs`.
  std::string urdf_sha256;
  /// URI as referenced (package:// or file://, normalised) -> SHA-256 of its content.
  std::map<std::string, std::string> files;
  /// By SHA-256.
  std::map<std::string, ModelBlob> blobs;
  /// Referenced files that could not be read, are too large, or have an unsupported type.
  std::vector<std::string> missing;
};

std::string sha256Hex(std::string_view data);

/// gzip stream of `data`; the same input always gives the same bytes. Throws std::runtime_error.
std::string gzip(std::string_view data);

/// Mesh and texture URIs of the URDF's visuals, each once, in document order. Collision geometry is
/// not drawn and left out. Empty when the string is not valid XML.
std::vector<std::string> urdfAssetUris(const std::string & urdf);

/// `path` with "." and ".." resolved textually; nullopt when it would leave its root.
std::optional<std::string> normalizeRelative(std::string_view path);

/// URI of `reference`, a relative file name found inside the file `uri` (an OBJ's mtllib, an MTL's
/// map_Kd); nullopt when it is absolute or leaves the package.
std::optional<std::string> siblingUri(const std::string & uri, std::string_view reference);

/// Read everything `urdf` needs. Returns nullopt when it is not valid URDF, or when `cancelled`
/// returns true (checked between files: compressing takes seconds on a small computer).
std::optional<RobotModel> buildRobotModel(
  const std::string & urdf, const std::string & frame, const PackageResolver & resolve,
  const ModelLimits & limits = {}, const std::function<bool()> & cancelled = {});

/// The `model/manifest` payload.
Json::Value manifestMessage(const RobotModel & model);

struct ManifestSummary
{
  std::string revision;
  /// SHA-256 -> number of parts.
  std::map<std::string, std::size_t> blobs;
};

/// What an earlier manifest left on the broker; nullopt when the payload is not a manifest.
std::optional<ManifestSummary> parseManifest(std::string_view payload);

}  // namespace amphix::forge_bridge
