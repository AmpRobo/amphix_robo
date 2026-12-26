#pragma once

/// Turns ROS images into JPEG / PNG files the app can show, like rqt_image_view does for the
/// screen. Only needs OpenCV: cv_bridge is linked against the distribution's OpenCV, and a robot
/// with its own build (OpenCV_DIR, e.g. with CUDA) would end up with two of them in one process.
/// No ROS dependency, unit tested.

#include "amphix_forge_bridge/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace amphix::forge_bridge
{

struct ImageOptions
{
  /// px: wider images are scaled down to this; 0 = never. Compressed topics pass as they are.
  int max_width = 1280;
  /// JPEG quality, 1..100.
  int quality = 75;
  /// m: depth images run from black (0) to white (this and beyond); 0 = from the nearest to the
  /// farthest point of each image. Points without a depth are black.
  double depth_max = 0.0;
};

/// The fields of a sensor_msgs/Image; `data` is borrowed.
struct RawImage
{
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  /// Bytes per row.
  std::uint32_t step = 0;
  /// See sensor_msgs/image_encodings.hpp.
  std::string encoding;
  bool big_endian = false;
  const std::uint8_t * data = nullptr;
  std::size_t size = 0;
};

/// A raw image as JPEG. Never throws: an image that cannot be shown gives ImageFormat::Error.
ImagePayload encodeRawImage(const RawImage & image, const ImageOptions & options);

/// The data of a sensor_msgs/CompressedImage and its `format`. JPEG and 8-bit PNG pass unchanged;
/// 16-bit PNG, compressedDepth (PNG) and other files OpenCV reads become JPEG. Never throws.
ImagePayload encodeCompressedImage(
  const std::string & format, const std::uint8_t * data, std::size_t size,
  const ImageOptions & options);

}  // namespace amphix::forge_bridge
