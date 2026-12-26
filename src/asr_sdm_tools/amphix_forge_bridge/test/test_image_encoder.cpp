#include "amphix_forge_bridge/image_encoder.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace afb = amphix::forge_bridge;

namespace
{

/// A raw image over `pixels`, rows packed.
template <class T>
afb::RawImage raw(
  const std::string & encoding, std::uint32_t width, std::uint32_t height,
  const std::vector<T> & pixels)
{
  afb::RawImage image;
  image.width = width;
  image.height = height;
  image.encoding = encoding;
  image.size = pixels.size() * sizeof(T);
  image.step = static_cast<std::uint32_t>(image.size / height);
  image.data = reinterpret_cast<const std::uint8_t *>(pixels.data());
  return image;
}

cv::Mat decode(const afb::ImagePayload & payload)
{
  const std::vector<std::uint8_t> file(payload.data.begin(), payload.data.end());
  return cv::imdecode(file, cv::IMREAD_COLOR);
}

/// The colour in the middle, BGR.
::testing::AssertionResult middleIs(const cv::Mat & image, int b, int g, int r)
{
  if (image.empty()) {
    return ::testing::AssertionFailure() << "not an image";
  }
  const auto p = image.at<cv::Vec3b>(image.rows / 2, image.cols / 2);
  const bool ok = std::abs(p[0] - b) < 12 && std::abs(p[1] - g) < 12 && std::abs(p[2] - r) < 12;
  return (ok ? ::testing::AssertionSuccess() : ::testing::AssertionFailure())
         << "bgr " << int(p[0]) << " " << int(p[1]) << " " << int(p[2]);
}

template <class T>
std::vector<T> filled(std::size_t pixels, const std::vector<T> & pixel)
{
  std::vector<T> out;
  for (std::size_t i = 0; i < pixels; ++i) {
    out.insert(out.end(), pixel.begin(), pixel.end());
  }
  return out;
}

std::string file(const std::string & extension, const cv::Mat & image)
{
  std::vector<std::uint8_t> bytes;
  cv::imencode(extension, image, bytes);
  return std::string(bytes.begin(), bytes.end());
}

afb::ImagePayload compressed(
  const std::string & format, const std::string & data, const afb::ImageOptions & options = {})
{
  return afb::encodeCompressedImage(
    format, reinterpret_cast<const std::uint8_t *>(data.data()), data.size(), options);
}

}  // namespace

TEST(ImageEncoder, ColoursOfEveryLayout)
{
  using Bytes = std::vector<std::uint8_t>;
  const auto shows = [](const std::string & encoding, const Bytes & pixel, int b, int g, int r) {
    const auto pixels = filled(16 * 16, pixel);
    const auto out = afb::encodeRawImage(raw(encoding, 16, 16, pixels), {});
    EXPECT_EQ(out.format, afb::ImageFormat::Jpeg) << encoding << ": " << out.data;
    EXPECT_EQ(out.encoding, encoding);
    EXPECT_TRUE(middleIs(decode(out), b, g, r)) << encoding;
  };
  shows("rgb8", {200, 100, 30}, 30, 100, 200);
  shows("bgr8", {200, 100, 30}, 200, 100, 30);
  shows("rgba8", {200, 100, 30, 9}, 30, 100, 200);
  shows("bgra8", {200, 100, 30, 9}, 200, 100, 30);
  shows("mono8", {77}, 77, 77, 77);
  shows("uyvy", {128, 126}, 128, 128, 128);

  // Two pixels share u and v: neutral chroma gives gray.
  const auto yuyv = filled(8 * 16, Bytes{126, 128, 126, 128});
  EXPECT_TRUE(middleIs(decode(afb::encodeRawImage(raw("yuyv", 16, 16, yuyv), {})), 128, 128, 128));

  // 16 bits, also in the other byte order.
  const auto rgb16 = filled(16 * 16, std::vector<std::uint16_t>{200 << 8, 100 << 8, 30 << 8});
  EXPECT_TRUE(middleIs(decode(afb::encodeRawImage(raw("rgb16", 16, 16, rgb16), {})), 30, 100, 200));
  const auto swapped = filled(16 * 16, std::vector<std::uint16_t>{200, 100, 30});
  auto big_endian = raw("rgb16", 16, 16, swapped);
  big_endian.big_endian = true;
  EXPECT_TRUE(middleIs(decode(afb::encodeRawImage(big_endian, {})), 30, 100, 200));

  // Bayer: only the red sites of an RGGB pattern are lit.
  Bytes bayer(16 * 16, 0);
  for (int y = 0; y < 16; y += 2) {
    for (int x = 0; x < 16; x += 2) {
      bayer[y * 16 + x] = 200;
    }
  }
  EXPECT_TRUE(
    middleIs(decode(afb::encodeRawImage(raw("bayer_rggb8", 16, 16, bayer), {})), 0, 0, 200));
}

TEST(ImageEncoder, DepthRunsFromNearToFar)
{
  // Left 0.5 m, middle no depth, right 2 m.
  std::vector<std::uint16_t> mm(48 * 16);
  std::vector<float> m(48 * 16);
  for (int i = 0; i < 48 * 16; ++i) {
    const int part = i % 48 / 16;
    mm[i] = part == 0 ? 500 : part == 1 ? 0 : 2000;
    m[i] = part == 0 ? 0.5f : part == 1 ? std::numeric_limits<float>::quiet_NaN() : 2.0f;
  }
  const auto levels = [](const afb::ImagePayload & payload) {
    const cv::Mat image = decode(payload);
    std::vector<int> out;
    for (const int x : {8, 24, 40}) {
      out.push_back(image.empty() ? -1 : image.at<cv::Vec3b>(8, x)[0]);
    }
    return out;
  };
  const auto near = [](const std::vector<int> & a, const std::vector<int> & b) {
    return std::abs(a[0] - b[0]) < 6 && std::abs(a[1] - b[1]) < 6 && std::abs(a[2] - b[2]) < 6;
  };
  afb::ImageOptions fixed;
  fixed.depth_max = 4.0;
  for (const auto & image : {raw("16UC1", 48, 16, mm), raw("32FC1", 48, 16, m)}) {
    EXPECT_TRUE(near(levels(afb::encodeRawImage(image, {})), {0, 0, 255})) << image.encoding;
    EXPECT_TRUE(near(levels(afb::encodeRawImage(image, fixed)), {32, 0, 128})) << image.encoding;
  }
  // Nothing to tell apart: gray, and black when there is no depth at all.
  const std::vector<std::uint16_t> flat(48 * 16, 700);
  EXPECT_TRUE(near(levels(afb::encodeRawImage(raw("16UC1", 48, 16, flat), {})), {128, 128, 128}));
  const std::vector<std::uint16_t> none(48 * 16, 0);
  EXPECT_TRUE(near(levels(afb::encodeRawImage(raw("16UC1", 48, 16, none), {})), {0, 0, 0}));
}

TEST(ImageEncoder, ScalesWideImagesDown)
{
  const std::vector<std::uint8_t> pixels(400 * 200, 50);
  afb::ImageOptions options;
  options.max_width = 100;
  const auto out = afb::encodeRawImage(raw("mono8", 400, 200, pixels), options);
  EXPECT_EQ(out.width, 400u);  // the ROS image's size
  EXPECT_EQ(out.height, 200u);
  EXPECT_EQ(decode(out).size(), cv::Size(100, 50));
  options.max_width = 0;
  EXPECT_EQ(
    decode(afb::encodeRawImage(raw("mono8", 400, 200, pixels), options)).size(),
    cv::Size(400, 200));
}

TEST(ImageEncoder, SaysWhyAnImageCannotBeShown)
{
  const std::vector<std::uint8_t> pixels(16 * 16 * 3, 50);
  const auto unknown = afb::encodeRawImage(raw("32SC4", 16, 16, pixels), {});
  EXPECT_EQ(unknown.format, afb::ImageFormat::Error);
  EXPECT_NE(unknown.data.find("32SC4"), std::string::npos);

  // Sizes that promise more than there is must not be read.
  auto truncated = raw("rgb8", 16, 16, pixels);
  truncated.size -= 1;
  EXPECT_EQ(afb::encodeRawImage(truncated, {}).format, afb::ImageFormat::Error);
  auto narrow = raw("rgb8", 16, 16, pixels);
  narrow.step = 16;
  EXPECT_EQ(afb::encodeRawImage(narrow, {}).format, afb::ImageFormat::Error);
  auto empty = raw("rgb8", 16, 16, pixels);
  empty.width = 0;
  EXPECT_EQ(afb::encodeRawImage(empty, {}).format, afb::ImageFormat::Error);

  EXPECT_EQ(compressed("jpeg", "").format, afb::ImageFormat::Error);
  EXPECT_EQ(compressed("h264", "not an image").format, afb::ImageFormat::Error);
  EXPECT_EQ(compressed("16UC1; compressedDepth png", "short").format, afb::ImageFormat::Error);
  EXPECT_EQ(
    compressed("16UC1; compressedDepth rvl", std::string(40, 'x')).format, afb::ImageFormat::Error);
}

TEST(ImageEncoder, PassesCompressedFilesOn)
{
  const cv::Mat colour(16, 16, CV_8UC3, cv::Scalar(30, 100, 200));
  const auto jpeg = file(".jpg", colour);
  const auto as_jpeg = compressed("rgb8; jpeg compressed bgr8", jpeg);
  EXPECT_EQ(as_jpeg.format, afb::ImageFormat::Jpeg);
  EXPECT_EQ(as_jpeg.data, jpeg);
  const auto png = file(".png", colour);
  const auto as_png = compressed("png", png);
  EXPECT_EQ(as_png.format, afb::ImageFormat::Png);
  EXPECT_EQ(as_png.data, png);

  // A browser would show 16-bit depth nearly black.
  cv::Mat depth(16, 48, CV_16UC1, cv::Scalar(500));
  depth.colRange(24, 48).setTo(2000);
  const auto as_depth = compressed("16UC1; png compressed", file(".png", depth));
  EXPECT_EQ(as_depth.format, afb::ImageFormat::Jpeg);
  EXPECT_EQ(as_depth.width, 48u);
  EXPECT_TRUE(middleIs(decode(as_depth), 255, 255, 255));

  // Anything else OpenCV reads.
  const auto as_bmp = compressed("bmp", file(".bmp", colour));
  EXPECT_EQ(as_bmp.format, afb::ImageFormat::Jpeg);
  EXPECT_TRUE(middleIs(decode(as_bmp), 30, 100, 200));
}

TEST(ImageEncoder, CompressedDepth)
{
  // 32FC1: inverse depth quantised as a / z + b.
  const float a = 10000.0f;
  const float b = 1.0f;
  const auto quantise = [&](float z) { return static_cast<std::uint16_t>(std::lround(a / z + b)); };
  cv::Mat inverse(16, 48, CV_16UC1, cv::Scalar(quantise(1.0f)));
  inverse.colRange(24, 48).setTo(quantise(3.0f));
  std::string data(12, '\0');
  std::memcpy(&data[4], &a, 4);
  std::memcpy(&data[8], &b, 4);
  afb::ImageOptions options;
  options.depth_max = 4.0;
  const auto out = compressed("32FC1; compressedDepth png", data + file(".png", inverse), options);
  ASSERT_EQ(out.format, afb::ImageFormat::Jpeg) << out.data;
  const cv::Mat image = decode(out);
  EXPECT_NEAR(image.at<cv::Vec3b>(8, 8)[0], 64, 6);    // 1 m of 4
  EXPECT_NEAR(image.at<cv::Vec3b>(8, 40)[0], 191, 6);  // 3 m of 4

  cv::Mat mm(16, 48, CV_16UC1, cv::Scalar(2000));
  const auto plain =
    compressed("16UC1; compressedDepth", std::string(12, '\0') + file(".png", mm), options);
  ASSERT_EQ(plain.format, afb::ImageFormat::Jpeg) << plain.data;
  EXPECT_TRUE(middleIs(decode(plain), 128, 128, 128));
}
