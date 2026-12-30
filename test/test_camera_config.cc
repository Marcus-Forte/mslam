#include "mslam/config/CameraConfig.hh"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace {

constexpr const char *k_valid = R"({
  // a comment
  "width": 640, "height": 480,
  "fx": 415.5, "fy": 416.5, "cx": 319.5, "cy": 239.5,
  "translation": [0.05, -0.03, 0.1], "rotation": [0.1, 0.2, 0.3],
  "time_offset_ms": -7.5
})";

class CameraConfigTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    path_ = std::filesystem::temp_directory_path() /
            (std::string("mslam_camera_") + info->name() + ".jsonc");
  }
  void TearDown() override { std::filesystem::remove(path_); }

  mslam::CameraCalibration load(const std::string &text) {
    std::ofstream(path_) << text;
    return mslam::loadCameraCalibration(path_);
  }

  /// k_valid with @p from replaced must be refused, naming @p key.
  void expectRefused(const std::string &from, const std::string &to,
                     const std::string &key) {
    std::string text = k_valid;
    const auto at = text.find(from);
    ASSERT_NE(at, std::string::npos) << from;
    text.replace(at, from.size(), to);
    try {
      load(text);
      ADD_FAILURE() << "accepted " << to;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find(key), std::string::npos)
          << error.what();
    }
  }

  std::filesystem::path path_;
};

TEST_F(CameraConfigTest, ReadsEveryValue) {
  const auto camera = load(k_valid);
  EXPECT_EQ(camera.width, 640U);
  EXPECT_EQ(camera.height, 480U);
  EXPECT_EQ(camera.fx, 415.5);
  EXPECT_EQ(camera.fy, 416.5);
  EXPECT_EQ(camera.cx, 319.5);
  EXPECT_EQ(camera.cy, 239.5);
  EXPECT_EQ(camera.translation, (std::array<double, 3>{0.05, -0.03, 0.1}));
  EXPECT_EQ(camera.rotation, (std::array<double, 3>{0.1, 0.2, 0.3}));
  EXPECT_EQ(camera.time_offset_ms, -7.5);
}

TEST_F(CameraConfigTest, EveryKeyIsRequired) {
  expectRefused(R"("width": 640, )", "", "'width'");
  expectRefused(R"("height": 480,)", "", "'height'");
  expectRefused(R"("fx": 415.5, )", "", "'fx'");
  expectRefused(R"("fy": 416.5, )", "", "'fy'");
  expectRefused(R"("cx": 319.5, )", "", "'cx'");
  expectRefused(R"("cy": 239.5,)", "", "'cy'");
  expectRefused(R"("translation": [0.05, -0.03, 0.1], )", "", "'translation'");
  expectRefused(R"("rotation": [0.1, 0.2, 0.3],)", "", "'rotation'");
  expectRefused(R"(,
  "time_offset_ms": -7.5)",
                "", "'time_offset_ms'");
}

TEST_F(CameraConfigTest, RefusesBadValues) {
  expectRefused("640", "0", "'width'");
  expectRefused("640", "640.5", "'width'");
  expectRefused("480", "-480", "'height'");
  expectRefused("415.5", "0", "'fx'");
  expectRefused("416.5", "\"416.5\"", "'fy'");
  expectRefused("319.5", "[319.5]", "'cx'");
  expectRefused("[0.05, -0.03, 0.1]", "[50, -30, 100]", "'translation'"); // mm
  expectRefused("[0.1, 0.2, 0.3]", "[0.1, 0.2]", "'rotation'");
  expectRefused("-7.5", "-7500", "'time_offset_ms'"); // us
  expectRefused("\"fx\"", "\"distortion\": [0.1], \"fx\"", "distortion");
}

TEST_F(CameraConfigTest, AMissingFileIsNamed) {
  try {
    mslam::loadCameraCalibration("/nonexistent/camera.jsonc");
    FAIL();
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("/nonexistent/camera.jsonc"),
              std::string::npos);
  }
}

TEST_F(CameraConfigTest, ThePlaceholderOfTheRepositoryIsValid) {
  const auto camera =
      mslam::loadCameraCalibration(std::filesystem::path(MSLAM_SOURCE_DIR) /
                                   "config/camera_placeholder.jsonc");
  EXPECT_EQ(camera.width, 1536U);
  EXPECT_EQ(camera.height, 864U);
}

} // namespace
