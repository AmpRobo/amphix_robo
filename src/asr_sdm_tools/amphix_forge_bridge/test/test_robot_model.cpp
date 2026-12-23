#include <gtest/gtest.h>
#include <unistd.h>
#include <zlib.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "amphix_forge_bridge/protocol.hpp"
#include "amphix_forge_bridge/robot_model.hpp"

namespace afb = amphix::forge_bridge;
namespace fs = std::filesystem;

namespace
{

const char * kUrdf = R"(<robot name="r">
  <material name="skin"><texture filename="package://bot/textures/skin.png"/></material>
  <link name="base">
    <visual><geometry><mesh filename="package://bot/meshes/body.obj"/></geometry></visual>
    <visual><geometry><mesh filename="package://bot/meshes/../meshes/body.obj"/></geometry></visual>
    <visual><geometry><box size="1 1 1"/></geometry></visual>
    <collision><geometry><mesh filename="package://bot/meshes/hull.stl"/></geometry></collision>
  </link>
  <link name="tool">
    <visual><geometry><mesh filename="package://bot/meshes/tool.stl"/></geometry></visual>
    <visual><geometry><mesh filename="package://bot/meshes/arm.dae"/></geometry></visual>
    <visual><geometry><mesh filename="package://other/meshes/x.stl"/></geometry></visual>
    <visual><geometry><mesh filename="package://bot/../../etc/passwd.obj"/></geometry></visual>
    <visual><geometry><mesh filename="http://example.com/x.obj"/></geometry></visual>
  </link>
</robot>)";

std::string gunzip(const std::string & data)
{
  z_stream stream{};
  EXPECT_EQ(inflateInit2(&stream, 15 + 16), Z_OK);
  std::string out(1 << 20, '\0');
  stream.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(data.data()));
  stream.avail_in = static_cast<uInt>(data.size());
  stream.next_out = reinterpret_cast<Bytef *>(out.data());
  stream.avail_out = static_cast<uInt>(out.size());
  EXPECT_EQ(inflate(&stream, Z_FINISH), Z_STREAM_END);
  out.resize(stream.total_out);
  inflateEnd(&stream);
  return out;
}

class RobotModelTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    root_ = fs::temp_directory_path() / ("afb_model_" + std::to_string(getpid()));
    fs::create_directories(root_ / "bot/meshes");
    fs::create_directories(root_ / "bot/textures");
    fs::create_directories(root_ / "build");
    // Installed as a link into the build tree, like colcon's --symlink-install.
    write("build/body.obj", "mtllib body.mtl\nv 0 0 0\nusemtl m\nf 1 1 1\n");
    fs::create_symlink(root_ / "build/body.obj", root_ / "bot/meshes/body.obj");
    write("bot/meshes/body.mtl",
          "newmtl m\nKd 1 1 1\nmap_Kd body.png\r\n"
          "map_Bump -bm 0.5 ../textures/bump.png\nmap_Ks ../../../secret.png\n");
    write("bot/meshes/body.png", "png-1");
    write("bot/textures/bump.png", "png-2");
    write("bot/textures/skin.png", "png-1");  // same content as body.png
    write("bot/meshes/tool.stl", "solid");
    write("bot/meshes/hull.stl", "hull");
    write("bot/meshes/arm.dae", "<COLLADA/>");
  }
  void TearDown() override { fs::remove_all(root_); }

  void write(const std::string & path, const std::string & data)
  {
    std::ofstream(root_ / path, std::ios::binary) << data;
  }

  afb::PackageResolver resolver() const
  {
    return [root = root_](const std::string & package) -> std::optional<std::string> {
      return package == "bot" ? std::optional((root / package).string()) : std::nullopt;
    };
  }

  static bool has(const std::vector<std::string> & list, const std::string & item)
  {
    return std::find(list.begin(), list.end(), item) != list.end();
  }

  fs::path root_;
};

}  // namespace

TEST(RobotModel, HashAndCompression)
{
  EXPECT_EQ(afb::sha256Hex("abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  const std::string text(100000, 'x');
  const auto packed = afb::gzip(text);
  EXPECT_LT(packed.size(), 1000u);
  EXPECT_EQ(gunzip(packed), text);
  EXPECT_EQ(packed, afb::gzip(text));
  EXPECT_EQ(gunzip(afb::gzip("")), "");
}

TEST(RobotModel, UrisStayInsideTheirPackage)
{
  EXPECT_EQ(afb::normalizeRelative("a/./b/../c.obj"), "a/c.obj");
  EXPECT_FALSE(afb::normalizeRelative("../c.obj"));
  EXPECT_FALSE(afb::normalizeRelative("a/../../c.obj"));
  EXPECT_FALSE(afb::normalizeRelative(""));
  EXPECT_EQ(afb::siblingUri("package://p/meshes/a.obj", "a.mtl"), "package://p/meshes/a.mtl");
  EXPECT_EQ(afb::siblingUri("package://p/meshes/a.obj", "../t/a.png"), "package://p/t/a.png");
  EXPECT_FALSE(afb::siblingUri("package://p/meshes/a.obj", "../../q/a.png"));
  EXPECT_FALSE(afb::siblingUri("package://p/meshes/a.obj", "/etc/a.png"));
  EXPECT_FALSE(afb::siblingUri("package://p/meshes/a.obj", "http://x/a.png"));
  EXPECT_EQ(afb::siblingUri("file:///opt/r/a.obj", "a.mtl"), "file:///opt/r/a.mtl");
}

TEST_F(RobotModelTest, CollectsVisualFilesAndWhatTheyReferTo)
{
  const auto model = afb::buildRobotModel(kUrdf, "base_link", resolver());
  ASSERT_TRUE(model);
  std::vector<std::string> uris;
  for (const auto & [uri, sha] : model->files) {
    uris.push_back(uri);
    ASSERT_TRUE(model->blobs.count(sha)) << uri;
  }
  EXPECT_EQ(uris, (std::vector<std::string>{
                    "package://bot/meshes/body.mtl", "package://bot/meshes/body.obj",
                    "package://bot/meshes/body.png", "package://bot/meshes/tool.stl",
                    "package://bot/textures/bump.png", "package://bot/textures/skin.png"}));
  // Same content, sent once; plus the URDF itself.
  EXPECT_EQ(model->files.at("package://bot/meshes/body.png"),
            model->files.at("package://bot/textures/skin.png"));
  EXPECT_EQ(model->blobs.size(), 6u);
  EXPECT_EQ(gunzip(model->blobs.at(model->urdf_sha256).gzip), kUrdf);
  for (const auto & [sha, blob] : model->blobs) {
    const auto data = gunzip(blob.gzip);
    EXPECT_EQ(afb::sha256Hex(data), sha);
    EXPECT_EQ(data.size(), blob.size);
  }

  EXPECT_EQ(model->missing.size(), 5u);
  EXPECT_TRUE(has(model->missing, "package://bot/meshes/arm.dae"));    // not drawn by the app
  EXPECT_TRUE(has(model->missing, "package://other/meshes/x.stl"));    // unknown package
  EXPECT_TRUE(has(model->missing, "package://bot/../../etc/passwd.obj"));
  EXPECT_TRUE(has(model->missing, "http://example.com/x.obj"));
  EXPECT_TRUE(
    has(model->missing, "package://bot/meshes/body.mtl -> ../../../secret.png"));
}

TEST_F(RobotModelTest, RevisionFollowsTheContent)
{
  const auto first = afb::buildRobotModel(kUrdf, "base_link", resolver());
  const auto again = afb::buildRobotModel(kUrdf, "base_link", resolver());
  const auto frame = afb::buildRobotModel(kUrdf, "map", resolver());
  write("bot/meshes/tool.stl", "solid 2");
  const auto edited = afb::buildRobotModel(kUrdf, "base_link", resolver());
  ASSERT_TRUE(first && again && frame && edited);
  EXPECT_EQ(first->revision, again->revision);
  EXPECT_NE(first->revision, frame->revision);
  EXPECT_NE(first->revision, edited->revision);
}

TEST_F(RobotModelTest, LimitsCancellationAndInvalidUrdf)
{
  afb::ModelLimits limits;
  limits.max_file_bytes = 6;
  const auto model = afb::buildRobotModel(kUrdf, "base_link", resolver(), limits);
  ASSERT_TRUE(model);
  EXPECT_FALSE(model->files.count("package://bot/meshes/body.obj"));
  EXPECT_TRUE(has(model->missing, "package://bot/meshes/body.obj"));
  EXPECT_TRUE(model->files.count("package://bot/meshes/tool.stl"));

  EXPECT_FALSE(afb::buildRobotModel(kUrdf, "base_link", resolver(), {}, [] { return true; }));
  EXPECT_FALSE(afb::buildRobotModel("not xml", "base_link", resolver()));
  EXPECT_FALSE(afb::buildRobotModel("<sdf/>", "base_link", resolver()));
}

TEST_F(RobotModelTest, ManifestRoundTripAndParts)
{
  const auto model = afb::buildRobotModel(kUrdf, "base_link", resolver());
  ASSERT_TRUE(model);
  const auto payload = afb::encode(afb::manifestMessage(*model));
  const auto summary = afb::parseManifest(payload);
  ASSERT_TRUE(summary);
  EXPECT_EQ(summary->revision, model->revision);
  EXPECT_EQ(summary->blobs.size(), model->blobs.size());
  EXPECT_EQ(summary->blobs.at(model->urdf_sha256), 1u);

  afb::ModelBlob blob;
  blob.gzip = std::string(afb::kModelChunkBytes, 'a') + "b";
  ASSERT_EQ(blob.parts(), 2u);
  EXPECT_EQ(blob.part(0).size(), afb::kModelChunkBytes);
  EXPECT_EQ(blob.part(1), "b");

  EXPECT_FALSE(afb::parseManifest(""));
  EXPECT_FALSE(afb::parseManifest("{}"));
  // Would become a topic to clear.
  EXPECT_FALSE(afb::parseManifest(R"({"rev":"x","blobs":[{"sha256":"../../info","parts":1}]})"));
}
