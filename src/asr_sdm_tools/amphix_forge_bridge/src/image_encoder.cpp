#include "amphix_forge_bridge/image_encoder.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cfloat>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace amphix::forge_bridge
{

namespace
{

constexpr int kNoConversion = -1;

/// How an encoding is laid out in memory and which cv::cvtColor code makes it BGR.
struct Layout
{
  int type;
  int to_bgr = kNoConversion;
};

/// Encodings shown by their colours or brightness; depth is handled apart (see isDepth).
const Layout * findLayout(const std::string & encoding)
{
  // OpenCV names a Bayer pattern by its second row, ROS by its first.
  static const std::unordered_map<std::string, Layout> kLayouts = {
    {"bgr8", {CV_8UC3}},
    {"8UC3", {CV_8UC3}},
    {"rgb8", {CV_8UC3, cv::COLOR_RGB2BGR}},
    {"bgra8", {CV_8UC4, cv::COLOR_BGRA2BGR}},
    {"8UC4", {CV_8UC4, cv::COLOR_BGRA2BGR}},
    {"rgba8", {CV_8UC4, cv::COLOR_RGBA2BGR}},
    {"bgr16", {CV_16UC3}},
    {"rgb16", {CV_16UC3, cv::COLOR_RGB2BGR}},
    {"bgra16", {CV_16UC4, cv::COLOR_BGRA2BGR}},
    {"rgba16", {CV_16UC4, cv::COLOR_RGBA2BGR}},
    {"mono8", {CV_8UC1}},
    {"8UC1", {CV_8UC1}},
    {"mono16", {CV_16UC1}},
    {"bayer_rggb8", {CV_8UC1, cv::COLOR_BayerBG2BGR}},
    {"bayer_bggr8", {CV_8UC1, cv::COLOR_BayerRG2BGR}},
    {"bayer_gbrg8", {CV_8UC1, cv::COLOR_BayerGR2BGR}},
    {"bayer_grbg8", {CV_8UC1, cv::COLOR_BayerGB2BGR}},
    {"bayer_rggb16", {CV_16UC1, cv::COLOR_BayerBG2BGR}},
    {"bayer_bggr16", {CV_16UC1, cv::COLOR_BayerRG2BGR}},
    {"bayer_gbrg16", {CV_16UC1, cv::COLOR_BayerGR2BGR}},
    {"bayer_grbg16", {CV_16UC1, cv::COLOR_BayerGB2BGR}},
    {"uyvy", {CV_8UC2, cv::COLOR_YUV2BGR_UYVY}},
    {"yuv422", {CV_8UC2, cv::COLOR_YUV2BGR_UYVY}},
    {"yuyv", {CV_8UC2, cv::COLOR_YUV2BGR_YUY2}},
    {"yuv422_yuy2", {CV_8UC2, cv::COLOR_YUV2BGR_YUY2}},
    {"nv21", {CV_8UC1, cv::COLOR_YUV2BGR_NV21}},
  };
  const auto it = kLayouts.find(encoding);
  return it == kLayouts.end() ? nullptr : &it->second;
}

/// Millimetres in 16UC1, metres in 32FC1 (REP 118).
bool isDepth(const std::string & encoding)
{
  return encoding == "16UC1" || encoding == "32FC1";
}

/// The pixels of `image` as a matrix; borrows its data unless the byte order has to change.
cv::Mat view(const RawImage & image, int type, std::uint32_t rows)
{
  const std::size_t row_bytes = static_cast<std::size_t>(image.width) * CV_ELEM_SIZE(type);
  if (image.width == 0 || rows == 0) {
    throw std::runtime_error("the image is empty");
  }
  if (
    !image.data || image.step < row_bytes ||
    image.size < static_cast<std::size_t>(image.step) * (rows - 1) + row_bytes) {
    throw std::runtime_error("the image has less data than its size says");
  }
  const cv::Mat borrowed(
    static_cast<int>(rows), static_cast<int>(image.width), type,
    const_cast<std::uint8_t *>(image.data), image.step);
  const std::size_t word = CV_ELEM_SIZE1(type);
  if (!image.big_endian || word == 1) {
    return borrowed;
  }
  cv::Mat swapped = borrowed.clone();
  for (int y = 0; y < swapped.rows; ++y) {
    auto * row = swapped.ptr<std::uint8_t>(y);
    for (std::size_t i = 0; i < row_bytes; i += word) {
      std::reverse(row + i, row + i + word);
    }
  }
  return swapped;
}

/// Depth as brightness, see ImageOptions::depth_max. `metre` is one metre in the image's units.
cv::Mat depthToGray(const cv::Mat & depth, double metre, double depth_max)
{
  cv::Mat valid;  // neither 0 nor NaN nor infinite
  if (depth.depth() == CV_16U) {
    valid = depth > 0;
  } else {
    cv::inRange(depth, cv::Scalar(FLT_MIN), cv::Scalar(FLT_MAX), valid);
  }
  double near = 0.0;
  double far = depth_max * metre;
  if (depth_max <= 0.0) {
    cv::minMaxLoc(depth, &near, &far, nullptr, nullptr, valid);
    if (near >= far) {  // all the same: gray
      near = 0.0;
      far *= 2.0;
    }
  }
  cv::Mat gray(depth.size(), CV_8UC1, cv::Scalar(0));
  if (far > near) {
    cv::Mat scaled;
    const double scale = 255.0 / (far - near);
    depth.convertTo(scaled, CV_8UC1, scale, -near * scale);
    scaled.copyTo(gray, valid);
  }
  return gray;
}

/// `picture` (8 bit, gray or BGR) scaled to the width limit, as a JPEG file.
std::string toJpeg(const cv::Mat & picture, const ImageOptions & options)
{
  cv::Mat scaled = picture;
  if (options.max_width > 0 && picture.cols > options.max_width) {
    const int rows =
      std::max(1, cvRound(static_cast<double>(picture.rows) * options.max_width / picture.cols));
    cv::resize(picture, scaled, cv::Size(options.max_width, rows), 0, 0, cv::INTER_AREA);
  }
  std::vector<std::uint8_t> file;
  if (!cv::imencode(
        ".jpg", scaled, file, {cv::IMWRITE_JPEG_QUALITY, std::clamp(options.quality, 1, 100)})) {
    throw std::runtime_error("the image could not be compressed");
  }
  return std::string(file.begin(), file.end());
}

cv::Mat to8Bit(const cv::Mat & image)
{
  if (image.depth() == CV_8U) {
    return image;
  }
  if (image.depth() != CV_16U) {
    throw std::runtime_error("unsupported pixel type");
  }
  cv::Mat out;
  image.convertTo(out, CV_8U, 255.0 / 65535.0);
  return out;
}

ImagePayload failure(ImagePayload payload, const std::string & why)
{
  payload.format = ImageFormat::Error;
  payload.data = why;
  return payload;
}

/// A decoded file as JPEG: single-channel 16-bit and float images are taken for depth.
std::string decodedToJpeg(const cv::Mat & image, const ImageOptions & options)
{
  if (image.type() == CV_16UC1) {
    return toJpeg(depthToGray(image, 1000.0, options.depth_max), options);
  }
  if (image.type() == CV_32FC1) {
    return toJpeg(depthToGray(image, 1.0, options.depth_max), options);
  }
  cv::Mat picture = to8Bit(image);
  if (picture.channels() == 4) {
    cv::Mat bgr;
    cv::cvtColor(picture, bgr, cv::COLOR_BGRA2BGR);
    picture = bgr;
  }
  return toJpeg(picture, options);
}

cv::Mat decodeFile(const std::uint8_t * data, std::size_t size)
{
  const cv::Mat bytes(1, static_cast<int>(size), CV_8UC1, const_cast<std::uint8_t *>(data));
  return size > 0 ? cv::imdecode(bytes, cv::IMREAD_UNCHANGED) : cv::Mat();
}

/// image_transport's compressedDepth: a 12-byte header (int32 mode, 2 float parameters), then a
/// 16-bit PNG of the depth (16UC1) or of its quantised inverse (32FC1).
cv::Mat decodeCompressedDepth(
  const std::string & format, const std::uint8_t * data, std::size_t size)
{
  constexpr std::size_t kHeader = 12;
  if (format.find("rvl") != std::string::npos) {
    throw std::runtime_error("compressedDepth in RVL format is not supported, only PNG");
  }
  const cv::Mat image = size > kHeader ? decodeFile(data + kHeader, size - kHeader) : cv::Mat();
  if (image.type() != CV_16UC1 || image.empty()) {
    throw std::runtime_error("the depth image could not be decoded");
  }
  if (format.rfind("32FC1", 0) != 0) {
    return image;
  }
  float a = 0;
  float b = 0;
  std::memcpy(&a, data + 4, sizeof a);
  std::memcpy(&b, data + 8, sizeof b);
  cv::Mat depth(image.size(), CV_32FC1, cv::Scalar(0));
  for (int y = 0; y < image.rows; ++y) {
    const auto * in = image.ptr<std::uint16_t>(y);
    auto * out = depth.ptr<float>(y);
    for (int x = 0; x < image.cols; ++x) {
      if (in[x] != 0) {
        out[x] = a / (static_cast<float>(in[x]) - b);
      }
    }
  }
  return depth;
}

}  // namespace

ImagePayload encodeRawImage(const RawImage & image, const ImageOptions & options)
{
  ImagePayload payload;
  payload.width = image.width;
  payload.height = image.height;
  payload.encoding = image.encoding;
  try {
    if (isDepth(image.encoding)) {
      const bool millimetres = image.encoding == "16UC1";
      const cv::Mat depth = view(image, millimetres ? CV_16UC1 : CV_32FC1, image.height);
      payload.data =
        toJpeg(depthToGray(depth, millimetres ? 1000.0 : 1.0, options.depth_max), options);
    } else {
      const Layout * layout = findLayout(image.encoding);
      if (!layout) {
        return failure(std::move(payload), "unsupported encoding \"" + image.encoding + "\"");
      }
      // NV21 has a plane of half-size colour below the full-size brightness.
      const bool planar = image.encoding == "nv21";
      cv::Mat picture =
        to8Bit(view(image, layout->type, planar ? image.height + image.height / 2 : image.height));
      if (layout->to_bgr != kNoConversion) {
        cv::Mat bgr;
        cv::cvtColor(picture, bgr, layout->to_bgr);
        picture = bgr;
      }
      payload.data = toJpeg(picture, options);
    }
    payload.format = ImageFormat::Jpeg;
  } catch (const std::exception & err) {
    return failure(std::move(payload), err.what());
  }
  return payload;
}

ImagePayload encodeCompressedImage(
  const std::string & format, const std::uint8_t * data, std::size_t size,
  const ImageOptions & options)
{
  static const std::uint8_t kJpeg[] = {0xff, 0xd8, 0xff};
  static const std::uint8_t kPng[] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  /// In the IHDR chunk, which always comes first.
  constexpr std::size_t kPngBitDepthAt = 24;

  ImagePayload payload;
  payload.encoding = format;
  try {
    if (format.find("compressedDepth") != std::string::npos) {
      const cv::Mat depth = decodeCompressedDepth(format, data, size);
      payload.width = static_cast<std::uint32_t>(depth.cols);
      payload.height = static_cast<std::uint32_t>(depth.rows);
      payload.data = decodedToJpeg(depth, options);
      payload.format = ImageFormat::Jpeg;
      return payload;
    }
    if (size > sizeof kJpeg && std::equal(std::begin(kJpeg), std::end(kJpeg), data)) {
      payload.format = ImageFormat::Jpeg;
    } else if (
      size > kPngBitDepthAt && std::equal(std::begin(kPng), std::end(kPng), data) &&
      data[kPngBitDepthAt] <= 8) {
      payload.format = ImageFormat::Png;
    } else {
      const cv::Mat image = decodeFile(data, size);
      if (image.empty()) {
        return failure(std::move(payload), "unsupported image format \"" + format + "\"");
      }
      payload.width = static_cast<std::uint32_t>(image.cols);
      payload.height = static_cast<std::uint32_t>(image.rows);
      payload.data = decodedToJpeg(image, options);
      payload.format = ImageFormat::Jpeg;
      return payload;
    }
    payload.data.assign(reinterpret_cast<const char *>(data), size);
  } catch (const std::exception & err) {
    return failure(std::move(payload), err.what());
  }
  return payload;
}

}  // namespace amphix::forge_bridge
