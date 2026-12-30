#include "mslam/config/JsonConfig.hh"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace {

// A complete, valid configuration; `slam_extra` is spliced into the "slam"
// object (e.g. `, "imu_fusion": "dead_reckoning"`).
std::string configText(const std::string &slam_extra,
                       const std::string &map_extra = "",
                       const std::string &top_extra = "") {
  return R"({
    "imu": true,
    "lidar": true,
    "imu_acceleration_scale": 9.80665,
    "log_level": "info",
    "map_type": "voxel",
    "remote_scanner": "localhost:50051",
    "preprocessor": {
        "voxel_size": 0.1,
        "min_distance_to_center": 1.0,
        "min_intensity": 50,
        "downsample_filter": "voxel_hash",
        "deskew": true,
        "points_per_second": 200000
    },
    "map": { "resolution": 0.1, "max_points_per_voxel": 5)" +
         map_extra + R"( },
    "slam": {
        "optimizer_iterations": 3,
        "reg_iterations": 3,
        "max_correspondence_distance": 0.3)" +
         slam_extra + R"(
    })" + top_extra +
         "\n}";
}

class JsonConfigTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = std::filesystem::temp_directory_path() /
           (std::string("mslam_json_config_") + info->name());
    std::filesystem::create_directories(dir_);
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }

  mslam::SlamConfiguration load(const std::string &slam_extra,
                                const std::string &map_extra = "",
                                const std::string &top_extra = "") {
    const auto path = dir_ / "config.jsonc";
    std::ofstream(path) << configText(slam_extra, map_extra, top_extra);
    return mslam::loadConfig(path);
  }

  std::filesystem::path dir_;
};

TEST_F(JsonConfigTest, ImuFusionDefaultsToPreintegrationFactorWhenAbsent) {
  EXPECT_EQ(load("").parameters.imu_fusion,
            mslam::ImuFusion::PreintegrationFactor);
}

TEST_F(JsonConfigTest, CameraIsOffWhenAbsentAndParsesBothValues) {
  EXPECT_FALSE(load("").with_camera);
  EXPECT_TRUE(load("", "", R"(, "camera": true)").with_camera);
  EXPECT_FALSE(load("", "", R"(, "camera": false)").with_camera);
  std::ostringstream printed;
  printed << load("", "", R"(, "camera": true)");
  EXPECT_NE(printed.str().find("Camera: 1\n"), std::string::npos);
}

TEST_F(JsonConfigTest, CameraThatIsNotABooleanIsRejected) {
  for (const char *bad : {R"("on")", "1", "{}", "[true]"}) {
    try {
      load("", "", std::string(R"(, "camera": )") + bad);
      ADD_FAILURE() << "accepted " << bad;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find("camera"), std::string::npos)
          << error.what();
    }
  }
}

TEST_F(JsonConfigTest, ImuFusionParsesBothValues) {
  EXPECT_EQ(
      load(R"(, "imu_fusion": "preintegration_factor")").parameters.imu_fusion,
      mslam::ImuFusion::PreintegrationFactor);
  EXPECT_EQ(load(R"(, "imu_fusion": "dead_reckoning")").parameters.imu_fusion,
            mslam::ImuFusion::DeadReckoning);
}

TEST_F(JsonConfigTest, ImuFusionRejectsAnInvalidValue) {
  EXPECT_THROW(load(R"(, "imu_fusion": "kalman")"), std::runtime_error);
  EXPECT_THROW(load(R"(, "imu_fusion": 1)"), std::runtime_error);
}

TEST_F(JsonConfigTest, RegistrationMetricDefaultsToPointToPlaneWhenAbsent) {
  EXPECT_EQ(load("").parameters.registration_metric,
            mslam::RegistrationMetric::PointToPlane);
}

TEST_F(JsonConfigTest, RegistrationMetricParsesBothValues) {
  EXPECT_EQ(load(R"(, "registration_metric": "point_to_plane")")
                .parameters.registration_metric,
            mslam::RegistrationMetric::PointToPlane);
  EXPECT_EQ(load(R"(, "registration_metric": "point_to_point")")
                .parameters.registration_metric,
            mslam::RegistrationMetric::PointToPoint);
}

TEST_F(JsonConfigTest, RegistrationMetricRejectsAnInvalidValue) {
  try {
    load(R"(, "registration_metric": "gicp")");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("registration_metric"), std::string::npos)
        << message;
    EXPECT_NE(message.find("point_to_plane"), std::string::npos) << message;
    EXPECT_NE(message.find("point_to_point"), std::string::npos) << message;
  }
  EXPECT_THROW(load(R"(, "registration_metric": 1)"), std::runtime_error);
}

TEST_F(JsonConfigTest, StrategyDefaultsToOdometryWhenAbsent) {
  EXPECT_EQ(load("").strategy, mslam::SlamStrategy::Odometry);
}

TEST_F(JsonConfigTest, StrategyParsesBothValues) {
  EXPECT_EQ(load(R"(, "strategy": "odometry")").strategy,
            mslam::SlamStrategy::Odometry);
  EXPECT_EQ(load(R"(, "strategy": "pose_graph")").strategy,
            mslam::SlamStrategy::PoseGraph);
}

TEST_F(JsonConfigTest, StrategyRejectsAnInvalidValue) {
  EXPECT_THROW(load(R"(, "strategy": "icp")"), std::runtime_error);
  EXPECT_THROW(load(R"(, "strategy": 1)"), std::runtime_error);
}

TEST_F(JsonConfigTest, PoseGraphDefaultsWhenTheBlockIsAbsent) {
  const auto pg = load("").pose_graph;
  const mslam::PoseGraphParameters d;
  EXPECT_EQ(pg.keyframe_distance, 0.5);
  EXPECT_EQ(pg.keyframe_angle, 0.26);
  EXPECT_EQ(pg.keyframe_max_interval_s, 0.0);
  EXPECT_EQ(pg.loop_search_radius, 2.0);
  EXPECT_EQ(pg.loop_min_separation, 10U);
  EXPECT_EQ(pg.loop_submap_keyframes, 2U);
  EXPECT_EQ(pg.loop_max_rms, 0.05);
  EXPECT_EQ(pg.loop_min_matched_fraction, 0.6);
  EXPECT_EQ(pg.optimizer_iterations, 20U);
  EXPECT_FALSE(pg.synchronous);
  EXPECT_EQ(pg.odometry_sigma_translation, d.odometry_sigma_translation);
}

TEST_F(JsonConfigTest, PoseGraphMiniMapSettingsFollowTheMapBlock) {
  const auto config = load("");
  EXPECT_EQ(config.pose_graph.mini_map_voxel_size,
            config.map_parameters.resolution);
  EXPECT_EQ(config.pose_graph.max_points_per_voxel,
            config.map_parameters.max_points_per_voxel);
}

TEST_F(JsonConfigTest, PoseGraphRejectsTheRemovedMapKeysAsUnknown) {
  for (const char *key :
       {R"("mini_map_voxel_size": 0.05)", R"("max_points_per_voxel": 3)"}) {
    EXPECT_THROW(load("", "", std::string(", \"pose_graph\": {") + key + "}"),
                 std::runtime_error)
        << key;
  }
}

TEST_F(JsonConfigTest, PoseGraphBlockParsesEveryKey) {
  const auto pg = load("", "", R"(, "pose_graph": {
      "keyframe_distance": 1.0, "keyframe_angle": 0.5,
      "keyframe_max_interval_s": 5.0,
      "loop_search_radius": 3.0, "loop_min_separation": 20,
      "loop_submap_keyframes": 0, "loop_max_rms": 0.1,
      "loop_min_matched_fraction": 1.0, "loop_sigma_translation": 0.03,
      "loop_sigma_rotation": 0.006, "odometry_sigma_translation": 0.07,
      "odometry_sigma_rotation": 0.02, "optimizer_iterations": 7,
      "synchronous": true })")
                      .pose_graph;
  EXPECT_EQ(pg.keyframe_distance, 1.0);
  EXPECT_EQ(pg.keyframe_angle, 0.5);
  EXPECT_EQ(pg.keyframe_max_interval_s, 5.0);
  EXPECT_EQ(pg.loop_search_radius, 3.0);
  EXPECT_EQ(pg.loop_min_separation, 20U);
  EXPECT_EQ(pg.loop_submap_keyframes, 0U);
  EXPECT_EQ(pg.loop_max_rms, 0.1);
  EXPECT_EQ(pg.loop_min_matched_fraction, 1.0);
  EXPECT_EQ(pg.loop_sigma_translation, 0.03);
  EXPECT_EQ(pg.loop_sigma_rotation, 0.006);
  EXPECT_EQ(pg.odometry_sigma_translation, 0.07);
  EXPECT_EQ(pg.odometry_sigma_rotation, 0.02);
  EXPECT_EQ(pg.optimizer_iterations, 7U);
  EXPECT_TRUE(pg.synchronous);
}

TEST_F(JsonConfigTest, PartialPoseGraphBlockKeepsTheOtherDefaults) {
  const auto pg =
      load("", "", R"(, "pose_graph": { "synchronous": true })").pose_graph;
  EXPECT_TRUE(pg.synchronous);
  EXPECT_EQ(pg.keyframe_distance, 0.5);
}

TEST_F(JsonConfigTest, PoseGraphRejectsOutOfRangeValues) {
  for (const char *bad :
       {R"("keyframe_distance": 0)", R"("keyframe_distance": -1)",
        R"("keyframe_angle": 0)", R"("keyframe_angle": 4)",
        R"("keyframe_max_interval_s": -1)", R"("loop_search_radius": 0)",
        R"("loop_min_separation": 0)", R"("loop_min_separation": 1.5)",
        R"("loop_submap_keyframes": -1)", R"("loop_max_rms": 0)",
        R"("loop_min_matched_fraction": 0)",
        R"("loop_min_matched_fraction": 1.5)", R"("loop_sigma_translation": 0)",
        R"("loop_sigma_rotation": -0.1)", R"("odometry_sigma_translation": 0)",
        R"("odometry_sigma_rotation": 0)", R"("optimizer_iterations": 0)",
        R"("keyframe_distance": "far")", R"("synchronous": 1)"}) {
    EXPECT_THROW(
        load("", "", std::string(R"(, "pose_graph": { )") + bad + " }"),
        std::runtime_error)
        << bad;
  }
  EXPECT_THROW(load("", "", R"(, "pose_graph": 3)"), std::runtime_error);
}

TEST_F(JsonConfigTest, PoseGraphRejectsAnUnknownKeyAndNamesIt) {
  try {
    load("", "", R"(, "pose_graph": { "keyframe_distanse": 1.0 })");
    FAIL() << "expected std::runtime_error";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("pose_graph.keyframe_distanse"),
              std::string::npos)
        << error.what();
  }
}

TEST(ShippedConfigs, LoadThroughJsonConfig) {
  const std::filesystem::path root = MSLAM_SOURCE_DIR;
  const auto load_file = [](const std::filesystem::path &path) {
    return mslam::loadConfig(path);
  };
  // The owner edits config/mslam.jsonc for live runs (the strategy included),
  // so only require that it loads, whichever strategy it selects.
  EXPECT_NO_THROW(load_file(root / "config/mslam.jsonc"));
  // The deployment config sets the Mid-360's nominal IMU extrinsic.
  const auto deployment = load_file(root / "deployment/config/mslam.jsonc");
  ASSERT_TRUE(deployment.imu_extrinsic.has_value());
  EXPECT_EQ(deployment.imu_extrinsic->translation,
            (std::array<double, 3>{0.011, 0.02329, -0.04412}));
  EXPECT_EQ(deployment.imu_extrinsic->rotation,
            (std::array<double, 3>{0.0, 0.0, 0.0}));
  // Its images are those of deployment/config/msensor_config.json.
  ASSERT_TRUE(deployment.camera_calibration.has_value());
  EXPECT_EQ(deployment.camera_calibration->width, 1536U);
  EXPECT_EQ(deployment.camera_calibration->height, 864U);
  // The integration configs keep the IMU frame = LiDAR frame, so the
  // references in AGENTS.md and the absent-key path stay covered.
  EXPECT_FALSE(load_file(root / "test/integration/mslam.jsonc").imu_extrinsic);
  EXPECT_EQ(load_file(root / "test/integration/mslam.jsonc").strategy,
            mslam::SlamStrategy::Odometry);
  // No deskew_translation key: the translation deskew is the default.
  EXPECT_TRUE(load_file(root / "test/integration/mslam.jsonc")
                  .preprocessor.deskew_translation);
  EXPECT_FALSE(
      load_file(root / "test/integration/mslam_rotation_only_deskew.jsonc")
          .preprocessor.deskew_translation);
  const auto pose_graph =
      load_file(root / "test/integration/mslam_pose_graph.jsonc");
  EXPECT_EQ(pose_graph.strategy, mslam::SlamStrategy::PoseGraph);
  EXPECT_TRUE(pose_graph.pose_graph.synchronous);
}

TEST_F(JsonConfigTest, NumThreadsDefaultsToOneWhenAbsent) {
  EXPECT_EQ(load("").parameters.num_threads, 1U);
}

TEST_F(JsonConfigTest, NumThreadsParsesCountsAndZero) {
  EXPECT_EQ(load(R"(, "num_threads": 4)").parameters.num_threads, 4U);
  EXPECT_EQ(load(R"(, "num_threads": 0)").parameters.num_threads, 0U);
}

TEST_F(JsonConfigTest, NumThreadsRejectsAnInvalidValue) {
  EXPECT_THROW(load(R"(, "num_threads": "4")"), std::runtime_error);
  EXPECT_THROW(load(R"(, "num_threads": -1)"), std::runtime_error);
  EXPECT_THROW(load(R"(, "num_threads": 2.5)"), std::runtime_error);
  EXPECT_THROW(load(R"(, "num_threads": true)"), std::runtime_error);
  EXPECT_THROW(load(R"(, "num_threads": 257)"), std::runtime_error);
}

TEST_F(JsonConfigTest, RemovedSyclKeysSayTheyWereRemoved) {
  // slam.backend and a top-level "sycl" block must not be ignored silently.
  struct Case {
    const char *slam;
    const char *top_level;
    const char *names;
  };
  for (const Case &removed :
       {Case{R"(, "backend": "sycl")", "", "slam.backend"},
        Case{"", R"(, "sycl": {"enabled": true, "threads": 4})",
             "slam.num_threads"},
        Case{"", R"(, "sycl": {})", "slam.num_threads"}}) {
    try {
      load(removed.slam, "", removed.top_level);
      ADD_FAILURE() << "accepted " << removed.slam << removed.top_level;
    } catch (const std::runtime_error &error) {
      const std::string message = error.what();
      EXPECT_NE(message.find("was removed"), std::string::npos) << message;
      EXPECT_NE(message.find(removed.names), std::string::npos) << message;
    }
  }
}

TEST(SlamConfigurationPrint, ShowsTheThreads) {
  mslam::SlamConfiguration config;
  config.parameters.num_threads = 4;
  std::ostringstream out;
  out << config;
  EXPECT_NE(out.str().find("Threads: 4"), std::string::npos);
}

TEST_F(JsonConfigTest, MapSearchRadiusDefaultsToOneWhenAbsent) {
  EXPECT_EQ(load("").map_parameters.search_radius, 1);
}

TEST_F(JsonConfigTest, MapSearchRadiusParsesValidValues) {
  EXPECT_EQ(load("", R"(, "search_radius": 0)").map_parameters.search_radius,
            0);
  EXPECT_EQ(load("", R"(, "search_radius": 3)").map_parameters.search_radius,
            3);
  EXPECT_EQ(load("", R"(, "search_radius": 8)").map_parameters.search_radius,
            8);
}

TEST_F(JsonConfigTest, MapSearchRadiusRejectsAnInvalidValue) {
  EXPECT_THROW(load("", R"(, "search_radius": -1)"), std::runtime_error);
  EXPECT_THROW(load("", R"(, "search_radius": 9)"), std::runtime_error);
  EXPECT_THROW(load("", R"(, "search_radius": 1.5)"), std::runtime_error);
  EXPECT_THROW(load("", R"(, "search_radius": 2.0)"), std::runtime_error);
  EXPECT_THROW(load("", R"(, "search_radius": "2")"), std::runtime_error);
}

// --- imu_extrinsic ---

TEST_F(JsonConfigTest, ImuExtrinsicIsAbsentByDefault) {
  EXPECT_FALSE(load("").imu_extrinsic.has_value());
}

TEST_F(JsonConfigTest, ImuExtrinsicParsesTranslationAndRotation) {
  const auto config = load("", "",
                           R"(, "imu_extrinsic": {
        "translation": [0.011, 0.02329, -0.04412],
        "rotation": [0.1, -0.2, 3.0] })");
  ASSERT_TRUE(config.imu_extrinsic.has_value());
  EXPECT_EQ(config.imu_extrinsic->translation,
            (std::array<double, 3>{0.011, 0.02329, -0.04412}));
  EXPECT_EQ(config.imu_extrinsic->rotation,
            (std::array<double, 3>{0.1, -0.2, 3.0}));
}

TEST_F(JsonConfigTest, ImuExtrinsicKeysDefaultToZero) {
  const auto translation_only =
      load("", "", R"(, "imu_extrinsic": { "translation": [1, 2, 3] })");
  ASSERT_TRUE(translation_only.imu_extrinsic.has_value());
  EXPECT_EQ(translation_only.imu_extrinsic->translation,
            (std::array<double, 3>{1.0, 2.0, 3.0}));
  EXPECT_EQ(translation_only.imu_extrinsic->rotation,
            (std::array<double, 3>{0.0, 0.0, 0.0}));
  const auto rotation_only =
      load("", "", R"(, "imu_extrinsic": { "rotation": [0, 0, 1.5] })");
  ASSERT_TRUE(rotation_only.imu_extrinsic.has_value());
  EXPECT_EQ(rotation_only.imu_extrinsic->translation,
            (std::array<double, 3>{0.0, 0.0, 0.0}));
}

TEST_F(JsonConfigTest, ImuExtrinsicRejectsBadValuesAndNamesTheKey) {
  const auto message = [this](const std::string &block) {
    try {
      load("", "", ", \"imu_extrinsic\": " + block);
    } catch (const std::runtime_error &e) {
      return std::string(e.what());
    }
    return std::string("(accepted)");
  };
  EXPECT_NE(message("[0, 0, 0]").find("imu_extrinsic"), std::string::npos);
  EXPECT_NE(message(R"({ "translation": [0, 0] })").find("translation"),
            std::string::npos);
  EXPECT_NE(message(R"({ "translation": [0, 0, "1"] })").find("translation"),
            std::string::npos);
  EXPECT_NE(message(R"({ "rotation": [0, 0, 0, 0] })").find("rotation"),
            std::string::npos);
  EXPECT_NE(message(R"({ "rotation": 0.5 })").find("rotation"),
            std::string::npos);
  // Millimetres instead of metres.
  EXPECT_NE(
      message(R"({ "translation": [11.0, 23.29, -44.12] })").find("metres"),
      std::string::npos);
  EXPECT_NE(message(R"({ "translation": [0, 0, 0], "lever_arm": [0, 0, 0] })")
                .find("imu_extrinsic.lever_arm"),
            std::string::npos);
}

TEST(SlamConfigurationPrint, ShowsTheImuExtrinsic) {
  mslam::SlamConfiguration config;
  std::ostringstream without;
  without << config;
  EXPECT_NE(without.str().find("IMU Extrinsic: none"), std::string::npos);
  config.imu_extrinsic = mslam::ImuExtrinsic{{0.011, 0.02329, -0.04412}, {}};
  std::ostringstream with;
  with << config;
  EXPECT_NE(
      with.str().find("IMU Extrinsic: translation [0.011 0.02329 -0.04412] m, "
                      "rotation [0 0 0] rad"),
      std::string::npos)
      << with.str();
}

// --- camera_calibration ---

class CameraCalibrationConfigTest : public JsonConfigTest {
protected:
  static constexpr const char *k_valid = R"({
    "width": 640, "height": 480,
    "fx": 415.5, "fy": 416.5, "cx": 319.5, "cy": 239.5,
    "translation": [0.05, -0.03, 0.1], "rotation": [0.1, 0.2, 0.3],
    "time_offset_ms": -7.5
  })";

  mslam::SlamConfiguration loadBlock(const std::string &block) {
    return load("", "", ", \"camera_calibration\": " + block);
  }

  /// k_valid with @p from replaced must be refused, naming @p key.
  void expectRefused(const std::string &from, const std::string &to,
                     const std::string &key) {
    std::string text = k_valid;
    const auto at = text.find(from);
    ASSERT_NE(at, std::string::npos) << from;
    text.replace(at, from.size(), to);
    try {
      loadBlock(text);
      ADD_FAILURE() << "accepted " << to;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find("camera_calibration." + key),
                std::string::npos)
          << error.what();
    }
  }
};

TEST_F(CameraCalibrationConfigTest, IsAbsentByDefault) {
  const auto config = load("");
  EXPECT_FALSE(config.camera_calibration.has_value());
  EXPECT_FALSE(loadBlock("null").camera_calibration.has_value());
  std::ostringstream text;
  text << config;
  EXPECT_NE(text.str().find("Camera Calibration: none\n"), std::string::npos);
}

TEST_F(CameraCalibrationConfigTest, ReadsEveryValue) {
  const auto config = loadBlock(k_valid);
  ASSERT_TRUE(config.camera_calibration.has_value());
  const auto &camera = *config.camera_calibration;
  EXPECT_EQ(camera.width, 640U);
  EXPECT_EQ(camera.height, 480U);
  EXPECT_EQ(camera.fx, 415.5);
  EXPECT_EQ(camera.fy, 416.5);
  EXPECT_EQ(camera.cx, 319.5);
  EXPECT_EQ(camera.cy, 239.5);
  EXPECT_EQ(camera.translation, (std::array<double, 3>{0.05, -0.03, 0.1}));
  EXPECT_EQ(camera.rotation, (std::array<double, 3>{0.1, 0.2, 0.3}));
  EXPECT_EQ(camera.time_offset_ms, -7.5);
  // It does not switch the relay on.
  EXPECT_FALSE(config.with_camera);

  std::ostringstream printed;
  printed << config;
  EXPECT_NE(printed.str().find(
                "Camera Calibration: 640x480 fx 415.5 fy 416.5 cx 319.5 cy "
                "239.5 translation [0.05 -0.03 0.1] rotation [0.1 0.2 0.3] "
                "time_offset_ms -7.5\n"),
            std::string::npos)
      << printed.str();
}

TEST_F(CameraCalibrationConfigTest, EveryKeyIsRequired) {
  expectRefused(R"("width": 640, )", "", "width");
  expectRefused(R"("height": 480,)", "", "height");
  expectRefused(R"("fx": 415.5, )", "", "fx");
  expectRefused(R"("fy": 416.5, )", "", "fy");
  expectRefused(R"("cx": 319.5, )", "", "cx");
  expectRefused(R"("cy": 239.5,)", "", "cy");
  expectRefused(R"("translation": [0.05, -0.03, 0.1], )", "", "translation");
  expectRefused(R"("rotation": [0.1, 0.2, 0.3],)", "", "rotation");
  expectRefused(R"(,
    "time_offset_ms": -7.5)",
                "", "time_offset_ms");
}

TEST_F(CameraCalibrationConfigTest, RefusesBadValues) {
  expectRefused("640", "0", "width");
  expectRefused("640", "640.5", "width");
  expectRefused("480", "-480", "height");
  expectRefused("415.5", "0", "fx");
  expectRefused("416.5", "\"416.5\"", "fy");
  expectRefused("319.5", "[319.5]", "cx");
  expectRefused("[0.05, -0.03, 0.1]", "[50, -30, 100]", "translation"); // mm
  expectRefused("[0.1, 0.2, 0.3]", "[0.1, 0.2]", "rotation");
  expectRefused("-7.5", "-7500", "time_offset_ms"); // us
  expectRefused("\"fx\"", "\"distortion\": [0.1], \"fx\"", "distortion");
  EXPECT_THROW(loadBlock("[640, 480]"), std::runtime_error);
  EXPECT_THROW(loadBlock("true"), std::runtime_error);
}

// --- preprocessor.deskew_translation ---

// The test configuration with one text replaced (the replaced text must be in
// it), loaded from a file.
class DeskewTranslationConfigTest : public JsonConfigTest {
protected:
  mslam::SlamConfiguration loadReplacing(const std::string &from,
                                         const std::string &to) {
    std::string text = configText("");
    const auto at = text.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    text.replace(at, from.size(), to);
    const auto path = dir_ / "edited.jsonc";
    std::ofstream(path) << text;
    return mslam::loadConfig(path);
  }

  static constexpr const char *kDeskewOn = "\"deskew\": true,";
  static constexpr const char *kTranslationOn =
      "\"deskew\": true, \"deskew_translation\": true,";

  /// The message of the error loading throws, empty if it loads.
  std::string errorOf(const std::string &from, const std::string &to) {
    try {
      loadReplacing(from, to);
    } catch (const std::runtime_error &error) {
      return error.what();
    }
    return {};
  }
};

// The key absent: on exactly when deskew, points_per_second and imu allow it,
// and never an error.
TEST_F(DeskewTranslationConfigTest, IsOnWhenAbsentAndTheKeysAllowIt) {
  const auto config = load("");
  ASSERT_TRUE(config.with_imu);
  ASSERT_TRUE(config.preprocessor.deskew);
  ASSERT_GT(config.preprocessor.points_per_second, 0U);
  EXPECT_TRUE(config.preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, IsOffWithoutAnErrorWhenAbsentAndImuIsOff) {
  std::string text = configText("");
  const std::string from = "\"imu\": true,";
  text.replace(text.find(from), from.size(), "\"imu\": false,");
  const auto path = dir_ / "no_imu_no_key.jsonc";
  std::ofstream(path) << text;
  mslam::SlamConfiguration config;
  ASSERT_NO_THROW(config = mslam::loadConfig(path));
  EXPECT_FALSE(config.with_imu);
  EXPECT_TRUE(config.preprocessor.deskew);
  EXPECT_FALSE(config.preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, IsOffWhenAbsentAndDeskewIsOff) {
  const auto config = loadReplacing(kDeskewOn, "\"deskew\": false,");
  EXPECT_FALSE(config.preprocessor.deskew);
  EXPECT_FALSE(config.preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, IsOffWhenAbsentAndThePointRateIsZero) {
  const auto config = loadReplacing("\"points_per_second\": 200000",
                                    "\"points_per_second\": 0");
  EXPECT_EQ(config.preprocessor.points_per_second, 0U);
  EXPECT_FALSE(config.preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, ExplicitFalseIsOff) {
  EXPECT_FALSE(loadReplacing(kDeskewOn,
                             "\"deskew\": true, \"deskew_translation\": false,")
                   .preprocessor.deskew_translation);
}

TEST(DeskewTranslationDefault, AConfigBuiltInCodeKeepsTheRotationOnlyPath) {
  EXPECT_FALSE(mslam::SlamConfiguration{}.preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, ParsesBothValues) {
  EXPECT_TRUE(
      loadReplacing(kDeskewOn, kTranslationOn).preprocessor.deskew_translation);
  EXPECT_FALSE(loadReplacing(kDeskewOn,
                             "\"deskew\": true, \"deskew_translation\": false,")
                   .preprocessor.deskew_translation);
}

TEST_F(DeskewTranslationConfigTest, RejectsAValueThatIsNotABoolean) {
  for (const char *value : {"1", "\"on\"", "null", "0.5"}) {
    const std::string error = errorOf(
        kDeskewOn, std::string("\"deskew\": true, \"deskew_translation\": ") +
                       value + ",");
    EXPECT_NE(error.find("deskew_translation"), std::string::npos)
        << value << ": " << error;
  }
}

TEST_F(DeskewTranslationConfigTest, NeedsDeskewOn) {
  const std::string error =
      errorOf(kDeskewOn, "\"deskew\": false, \"deskew_translation\": true,");
  EXPECT_NE(error.find("preprocessor.deskew_translation"), std::string::npos)
      << error;
  EXPECT_NE(error.find("preprocessor.deskew"), std::string::npos) << error;
  // Off with deskew off is fine.
  EXPECT_NO_THROW(loadReplacing(
      kDeskewOn, "\"deskew\": false, \"deskew_translation\": false,"));
}

TEST_F(DeskewTranslationConfigTest, NeedsAPointRate) {
  const std::string error =
      errorOf("\"points_per_second\": 200000",
              "\"points_per_second\": 0, \"deskew_translation\": true");
  EXPECT_NE(error.find("preprocessor.deskew_translation"), std::string::npos)
      << error;
  EXPECT_NE(error.find("preprocessor.points_per_second"), std::string::npos)
      << error;
}

TEST_F(DeskewTranslationConfigTest, NeedsTheImu) {
  std::string text = configText("");
  const std::string from = "\"imu\": true,";
  text.replace(text.find(from), from.size(), "\"imu\": false,");
  const std::string key = "\"deskew\": true,";
  text.replace(text.find(key), key.size(), kTranslationOn);
  const auto path = dir_ / "no_imu.jsonc";
  std::ofstream(path) << text;
  try {
    mslam::loadConfig(path);
    FAIL() << "accepted deskew_translation without the IMU";
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("preprocessor.deskew_translation"),
              std::string::npos)
        << message;
    EXPECT_NE(message.find("imu"), std::string::npos) << message;
  }
}

TEST(ValidateDeskewTranslation, ChecksTheKeysTheFlagNeeds) {
  mslam::SlamConfiguration config;
  config.with_imu = true;
  config.preprocessor.deskew = true;
  config.preprocessor.points_per_second = 200000;
  config.preprocessor.deskew_translation = true;
  EXPECT_NO_THROW(mslam::validateDeskewTranslation(config));

  auto without = config;
  without.preprocessor.deskew = false;
  EXPECT_THROW(mslam::validateDeskewTranslation(without), std::runtime_error);
  without = config;
  without.preprocessor.points_per_second = 0;
  EXPECT_THROW(mslam::validateDeskewTranslation(without), std::runtime_error);
  without = config;
  without.with_imu = false;
  EXPECT_THROW(mslam::validateDeskewTranslation(without), std::runtime_error);

  // Off needs nothing.
  without.preprocessor.deskew_translation = false;
  EXPECT_NO_THROW(mslam::validateDeskewTranslation(without));
}

// --- runs_folder ---------------------------------------------------------

TEST_F(JsonConfigTest, RunsFolderIsNoneWhenAbsentOrEmpty) {
  EXPECT_EQ(load("").runs_folder, "");
  EXPECT_EQ(load("", "", R"(, "runs_folder": "")").runs_folder, "");
}

TEST_F(JsonConfigTest, RunsFolderStaysAsWritten) {
  for (const std::string path : {"runs", "../runs", "/data/runs"}) {
    const std::string extra = R"(, "runs_folder": ")" + path + '"';
    EXPECT_EQ(load("", "", extra).runs_folder, path);
  }

  // The map of the same file is still relative to the config file.
  const std::string extra =
      R"(, "runs_folder": "runs", "localization": { "map": "map.ply" })";
  const auto config = load("", "", extra);
  EXPECT_EQ(config.runs_folder, "runs");
  EXPECT_EQ(config.localization.map, (dir_ / "map.ply").string());

  const std::vector<mslam::ConfigOverride> overrides = {
      {"localization.map", "other.ply", "--map"}};
  const auto overridden =
      mslam::parseConfig(configText("", "", extra), dir_, overrides);
  EXPECT_EQ(overridden.runs_folder, "runs");
  EXPECT_EQ(overridden.localization.map, "other.ply");
}

TEST_F(JsonConfigTest, RunsFolderThatIsNotAStringNamesTheKey) {
  try {
    load("", "", R"(, "runs_folder": true)");
    FAIL() << "expected an error";
  } catch (const std::exception &error) {
    EXPECT_NE(std::string(error.what()).find("runs_folder"), std::string::npos)
        << error.what();
  }
}

TEST_F(JsonConfigTest, ATildeIsRefusedInBothPaths) {
  for (const char *extra :
       {R"(, "runs_folder": "~")", R"(, "runs_folder": "~/runs")",
        R"(, "localization": { "map": "~/a.ply" })"}) {
    EXPECT_THROW(load("", "", extra), std::exception) << extra;
  }
  // Only as the home directory's name.
  EXPECT_EQ(load("", "", R"(, "runs_folder": "~runs")").runs_folder, "~runs");
}

// --- slam.mode and the localization block -------------------------------

TEST_F(JsonConfigTest, ModeDefaultsToMappingWhenAbsent) {
  const auto config = load("");
  EXPECT_EQ(config.mode, mslam::SlamMode::Mapping);
  // The block is parsed in every mode, so a mapping start has the defaults.
  const mslam::LocalizationParameters defaults;
  EXPECT_TRUE(config.localization.map.empty());
  EXPECT_EQ(config.localization.init_scans, defaults.init_scans);
  EXPECT_EQ(config.localization.initial_position_sigma, 0.5);
  EXPECT_EQ(config.localization.initial_heading_sigma, 0.26);
}

TEST_F(JsonConfigTest, ModeParsesBothValues) {
  EXPECT_EQ(load(R"(, "mode": "mapping")").mode, mslam::SlamMode::Mapping);
  // The strategy stays the mapping strategy next to the localization mode.
  const auto config =
      load(R"(, "mode": "localization", "strategy": "pose_graph")", "",
           R"(, "localization": { "map": "/maps/a.ply" })");
  EXPECT_EQ(config.mode, mslam::SlamMode::Localization);
  EXPECT_EQ(config.strategy, mslam::SlamStrategy::PoseGraph);
}

TEST_F(JsonConfigTest, ModeRejectsAnInvalidValueAndNamesTheAllowedOnes) {
  try {
    load(R"(, "mode": "slam")");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("slam"), std::string::npos) << message;
    EXPECT_NE(message.find("mapping"), std::string::npos) << message;
    EXPECT_NE(message.find("localization"), std::string::npos) << message;
  }
  EXPECT_THROW(load(R"(, "mode": 1)"), std::runtime_error);
}

TEST(SlamModeText, RoundTripsAndRejectsOtherText) {
  for (const auto mode :
       {mslam::SlamMode::Mapping, mslam::SlamMode::Localization}) {
    EXPECT_EQ(mslam::parseSlamMode(mslam::toString(mode)), mode);
  }
  EXPECT_EQ(mslam::toString(mslam::SlamMode::Mapping), "mapping");
  EXPECT_EQ(mslam::toString(mslam::SlamMode::Localization), "localization");
  EXPECT_FALSE(mslam::parseSlamMode("Mapping").has_value());
  EXPECT_FALSE(mslam::parseSlamMode("").has_value());
  for (const auto strategy :
       {mslam::SlamStrategy::Odometry, mslam::SlamStrategy::PoseGraph}) {
    EXPECT_EQ(mslam::parseSlamStrategy(mslam::toString(strategy)), strategy);
  }
  EXPECT_FALSE(mslam::parseSlamStrategy("icp").has_value());
}

TEST_F(JsonConfigTest, LocalizationBlockParsesEveryKey) {
  const auto config =
      load(R"(, "mode": "localization")", "", R"(, "localization": {
      "map": "/maps/house.ply",
      "initial_pose": [1.5, -2.0, 0.25, 0.5],
      "initial_position_sigma": 1.0, "initial_heading_sigma": 0.5,
      "init_scans": 12, "init_attempts": 4, "init_min_matches": 2000,
      "init_min_matched_fraction": 0.9, "init_max_rms": 0.025,
      "still_max_gyro": 0.1, "still_max_accel_deviation": 0.7,
      "still_motion_samples": 8,
      "lost_min_matched_fraction": 0.4, "lost_max_rms": 0.1,
      "lost_scans": 6, "recover_min_matched_fraction": 0.6,
      "recover_max_rms": 0.04, "recover_scans": 7, "lost_timeout_s": 20.0
    })");
  const auto &loc = config.localization;
  EXPECT_EQ(loc.map, "/maps/house.ply");
  EXPECT_EQ(loc.initial_pose.x, 1.5);
  EXPECT_EQ(loc.initial_pose.y, -2.0);
  EXPECT_EQ(loc.initial_pose.z, 0.25);
  EXPECT_EQ(loc.initial_pose.heading, 0.5);
  EXPECT_EQ(loc.initial_position_sigma, 1.0);
  EXPECT_EQ(loc.initial_heading_sigma, 0.5);
  EXPECT_EQ(loc.init_scans, 12U);
  EXPECT_EQ(loc.init_attempts, 4U);
  EXPECT_EQ(loc.init_min_matches, 2000U);
  EXPECT_EQ(loc.init_min_matched_fraction, 0.9);
  EXPECT_EQ(loc.init_max_rms, 0.025);
  EXPECT_EQ(loc.still_max_gyro, 0.1);
  EXPECT_EQ(loc.still_max_accel_deviation, 0.7);
  EXPECT_EQ(loc.still_motion_samples, 8U);
  EXPECT_EQ(loc.lost_min_matched_fraction, 0.4);
  EXPECT_EQ(loc.lost_max_rms, 0.1);
  EXPECT_EQ(loc.lost_scans, 6U);
  EXPECT_EQ(loc.recover_min_matched_fraction, 0.6);
  EXPECT_EQ(loc.recover_max_rms, 0.04);
  EXPECT_EQ(loc.recover_scans, 7U);
  EXPECT_EQ(loc.lost_timeout_s, 20.0);
}

TEST_F(JsonConfigTest, LocalizationDefaultsAreThePlaceholdersOfThePlan) {
  const mslam::LocalizationParameters d;
  EXPECT_EQ(d.initial_pose.x, 0.0);
  EXPECT_EQ(d.initial_pose.heading, 0.0);
  EXPECT_EQ(d.initial_position_sigma, 0.5);
  EXPECT_EQ(d.initial_heading_sigma, 0.26);
  EXPECT_EQ(d.init_scans, 10U);
  EXPECT_EQ(d.init_attempts, 3U);
  EXPECT_EQ(d.init_min_matches, 1000U);
  EXPECT_EQ(d.init_min_matched_fraction, 0.95);
  EXPECT_EQ(d.init_max_rms, 0.02);
  EXPECT_EQ(d.still_max_gyro, 0.05);
  EXPECT_EQ(d.still_max_accel_deviation, 0.5);
  EXPECT_EQ(d.still_motion_samples, 5U);
  EXPECT_EQ(d.lost_min_matched_fraction, 0.5);
  EXPECT_EQ(d.lost_max_rms, 0.08);
  EXPECT_EQ(d.lost_scans, 5U);
  EXPECT_EQ(d.recover_min_matched_fraction, 0.7);
  EXPECT_EQ(d.recover_max_rms, 0.05);
  EXPECT_EQ(d.recover_scans, 5U);
  EXPECT_EQ(d.lost_timeout_s, 10.0);
}

TEST_F(JsonConfigTest, PartialLocalizationBlockKeepsTheOtherDefaults) {
  const auto loc =
      load("", "", R"(, "localization": { "init_scans": 20 })").localization;
  EXPECT_EQ(loc.init_scans, 20U);
  EXPECT_EQ(loc.init_attempts, 3U);
}

TEST_F(JsonConfigTest, LocalizationRejectsAnUnknownKeyAndNamesIt) {
  try {
    load("", "", R"(, "localization": { "initial_psoe": [0, 0, 0, 0] })");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("localization.initial_psoe"),
              std::string::npos)
        << error.what();
  }
  // The old name of the stillness key is gone.
  EXPECT_THROW(load("", "", R"(, "localization": { "still_min_samples": 5 })"),
               std::runtime_error);
  EXPECT_THROW(load("", "", R"(, "localization": 3)"), std::runtime_error);
}

TEST_F(JsonConfigTest, ARelativeMapResolvesAgainstTheConfigDirectory) {
  const auto relative =
      load("", "", R"(, "localization": { "map": "maps/house.ply" })");
  EXPECT_EQ(std::filesystem::path(relative.localization.map),
            dir_ / "maps" / "house.ply");
  const auto sibling =
      load("", "", R"(, "localization": { "map": "house.ply" })");
  EXPECT_EQ(std::filesystem::path(sibling.localization.map),
            dir_ / "house.ply");
}

TEST_F(JsonConfigTest, AnAbsoluteMapIsKept) {
  const auto config =
      load("", "", R"(, "localization": { "map": "/data/maps/house.ply" })");
  EXPECT_EQ(config.localization.map, "/data/maps/house.ply");
}

TEST_F(JsonConfigTest, AMapThatIsNotAStringIsRejected) {
  EXPECT_THROW(load("", "", R"(, "localization": { "map": 3 })"),
               std::runtime_error);
}

TEST_F(JsonConfigTest, InitialPoseNeedsExactlyFourNumbers) {
  for (const char *bad :
       {R"("initial_pose": [])", R"("initial_pose": [1, 2, 3])",
        R"("initial_pose": [1, 2, 3, 4, 5])", R"("initial_pose": "1,2,3,4")",
        R"("initial_pose": [1, 2, 3, "north"])",
        R"("initial_pose": {"x": 1})"}) {
    try {
      load("", "", std::string(R"(, "localization": { )") + bad + " }");
      FAIL() << "expected an error for " << bad;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find("initial_pose"),
                std::string::npos)
          << bad << ": " << error.what();
    }
  }
}

TEST_F(JsonConfigTest, LocalizationRejectsOutOfRangeValuesAndNamesTheKey) {
  for (const char *bad :
       {R"("initial_position_sigma": -0.1)", R"("initial_heading_sigma": -1)",
        R"("init_scans": 0)", R"("init_attempts": 0)",
        R"("init_min_matched_fraction": 1.5)",
        R"("init_min_matched_fraction": -0.1)", R"("init_max_rms": 0)",
        R"("init_max_rms": -0.01)", R"("still_max_gyro": 0)",
        R"("still_max_accel_deviation": 0)", R"("still_motion_samples": 0)",
        R"("lost_min_matched_fraction": 2)", R"("lost_max_rms": 0)",
        R"("lost_scans": 0)", R"("recover_min_matched_fraction": 1.1)",
        R"("recover_max_rms": 0)", R"("recover_scans": 0)",
        R"("lost_timeout_s": 0)", R"("lost_timeout_s": -5)"}) {
    const std::string key =
        std::string(bad).substr(1, std::string(bad).find('"', 1) - 1);
    try {
      load("", "", std::string(R"(, "localization": { )") + bad + " }");
      FAIL() << "expected an error for " << bad;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find(key), std::string::npos)
          << bad << ": " << error.what();
    }
  }
}

TEST_F(JsonConfigTest, LocalizationRejectsValuesOfTheWrongType) {
  for (const char *bad :
       {R"("init_scans": 2.5)", R"("init_scans": "10")", R"("init_scans": -1)",
        R"("init_max_rms": "small")", R"("lost_timeout_s": "ten")"}) {
    EXPECT_THROW(
        load("", "", std::string(R"(, "localization": { )") + bad + " }"),
        std::runtime_error)
        << bad;
  }
}

TEST_F(JsonConfigTest, TheRecoverGatesMustBeAtLeastAsStrictAsTheLostGates) {
  EXPECT_THROW(load("", "", R"(, "localization": {
      "lost_min_matched_fraction": 0.6, "recover_min_matched_fraction": 0.5 })"),
               std::runtime_error);
  EXPECT_THROW(load("", "", R"(, "localization": {
      "lost_max_rms": 0.05, "recover_max_rms": 0.06 })"),
               std::runtime_error);
  // Equal gates are fine.
  EXPECT_NO_THROW(load("", "", R"(, "localization": {
      "lost_min_matched_fraction": 0.6, "recover_min_matched_fraction": 0.6,
      "lost_max_rms": 0.05, "recover_max_rms": 0.05 })"));
}

TEST_F(JsonConfigTest, AMappingStartNeedsNoMap) {
  EXPECT_NO_THROW(load(R"(, "mode": "mapping")"));
  EXPECT_NO_THROW(load(""));
}

TEST_F(JsonConfigTest, ALocalizationStartNeedsAMap) {
  try {
    load(R"(, "mode": "localization")");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("localization.map"),
              std::string::npos)
        << error.what();
  }
  EXPECT_THROW(load(R"(, "mode": "localization")", "",
                    R"(, "localization": { "map": "" })"),
               std::runtime_error);
}

TEST_F(JsonConfigTest, ALocalizationStartNeedsTheImuAndTheLidar) {
  const auto write = [&](const std::string &from, const std::string &to) {
    auto text = configText(R"(, "mode": "localization")", "",
                           R"(, "localization": { "map": "/maps/a.ply" })");
    const auto at = text.find(from);
    EXPECT_NE(at, std::string::npos);
    text.replace(at, from.size(), to);
    const auto path = dir_ / "variant.jsonc";
    std::ofstream(path) << text;
    mslam::loadConfig(path);
  };
  EXPECT_NO_THROW(write(R"("imu": true)", R"("imu": true)"));
  try {
    write(R"("imu": true)", R"("imu": false)");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("imu"), std::string::npos)
        << error.what();
  }
  try {
    write(R"("lidar": true)", R"("lidar": false)");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("lidar"), std::string::npos)
        << error.what();
  }
}

TEST(ValidateLocalization, ChecksTheValuesAlwaysAndTheStartWhenLocalizing) {
  mslam::SlamConfiguration config;
  EXPECT_NO_THROW(mslam::validateLocalization(config)); // mapping, defaults

  auto bad = config;
  bad.localization.initial_pose.heading = std::nan("");
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
  bad = config;
  bad.localization.init_max_rms = std::numeric_limits<double>::infinity();
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
  bad = config;
  bad.localization.lost_scans = 0;
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);

  auto localizing = config;
  localizing.mode = mslam::SlamMode::Localization;
  localizing.with_imu = true;
  localizing.with_lidar = true;
  EXPECT_THROW(mslam::validateLocalization(localizing), std::runtime_error);
  localizing.localization.map = "map.ply";
  EXPECT_NO_THROW(mslam::validateLocalization(localizing));
  auto without = localizing;
  without.with_imu = false;
  EXPECT_THROW(mslam::validateLocalization(without), std::runtime_error);
  without = localizing;
  without.with_lidar = false;
  EXPECT_THROW(mslam::validateLocalization(without), std::runtime_error);
}

TEST(InitialPoseText, ParsesFourFiniteNumbers) {
  const auto pose = mslam::parseInitialPose("1.5,-2,0.25,3.14");
  ASSERT_TRUE(pose.has_value());
  EXPECT_EQ(pose->x, 1.5);
  EXPECT_EQ(pose->y, -2.0);
  EXPECT_EQ(pose->z, 0.25);
  EXPECT_EQ(pose->heading, 3.14);
  EXPECT_TRUE(mslam::parseInitialPose("0,0,0,0").has_value());
  EXPECT_TRUE(mslam::parseInitialPose("1e-3,0,0,0").has_value());
  for (const char *bad :
       {"", "1,2,3", "1,2,3,4,5", "1,2,3,", ",1,2,3", "1,,2,3", "1,2,3,x",
        "1,2,3,4x", "1, 2,3,4", "nan,0,0,0", "0,0,0,inf"}) {
    EXPECT_FALSE(mslam::parseInitialPose(bad).has_value()) << bad;
  }
}

TEST(LocalizationOverrides, MapImpliesLocalizationAndReplacesTheConfigsMap) {
  mslam::SlamConfiguration config;
  config.with_imu = true;
  config.localization.map = "from_config.ply";
  mslam::applyLocalizationOverrides(
      config, {.map = "x/from_cli.ply",
               .initial_pose = mslam::InitialPose{1, 2, 3, 0.5}});
  EXPECT_EQ(config.mode, mslam::SlamMode::Localization);
  EXPECT_EQ(config.localization.map, "x/from_cli.ply"); // as typed
  EXPECT_EQ(config.localization.initial_pose.y, 2.0);
  EXPECT_EQ(config.localization.initial_pose.heading, 0.5);
}

TEST(LocalizationOverrides, AreRefusedWhenTheyContradictOrAreIncomplete) {
  mslam::SlamConfiguration config;
  config.with_imu = true;

  auto c = config;
  EXPECT_THROW(mslam::applyLocalizationOverrides(
                   c, {.mode = mslam::SlamMode::Mapping, .map = "m.ply"}),
               std::runtime_error);
  // --mode localization without a map from either side.
  c = config;
  EXPECT_THROW(mslam::applyLocalizationOverrides(
                   c, {.mode = mslam::SlamMode::Localization}),
               std::runtime_error);
  // ... but the config's map is enough.
  c = config;
  c.localization.map = "m.ply";
  EXPECT_NO_THROW(mslam::applyLocalizationOverrides(
      c, {.mode = mslam::SlamMode::Localization}));
  // --initial-pose needs a localization start.
  c = config;
  EXPECT_THROW(mslam::applyLocalizationOverrides(
                   c, {.initial_pose = mslam::InitialPose{}}),
               std::runtime_error);
  // --mode mapping overrides a config that localizes (and needs no map).
  c = config;
  c.mode = mslam::SlamMode::Localization;
  c.localization.map = "m.ply";
  mslam::applyLocalizationOverrides(c, {.mode = mslam::SlamMode::Mapping});
  EXPECT_EQ(c.mode, mslam::SlamMode::Mapping);
  // The IMU is needed whichever side asked for the mode.
  c = config;
  c.with_imu = false;
  EXPECT_THROW(mslam::applyLocalizationOverrides(c, {.map = "m.ply"}),
               std::runtime_error);
}

// --- the initial alignment search (Step 4b) ------------------------------

TEST_F(JsonConfigTest, TheInitialAlignmentKeysHaveTheirDefaults) {
  const auto loc = load("").localization;
  EXPECT_EQ(loc.init_coarse_resolution, 0.5);
  EXPECT_EQ(loc.init_coarse_max_points_per_voxel, 8U);
  EXPECT_EQ(loc.init_coarse_gate, 1.0);
  EXPECT_EQ(loc.init_coarse_voxel, 0.1);
  EXPECT_EQ(loc.init_fine_gate, 0.3);
  EXPECT_EQ(loc.init_fine_voxel, 0.05);
  EXPECT_EQ(loc.init_reg_iterations, 30U);
  EXPECT_EQ(loc.init_optimizer_iterations, 5U);
  EXPECT_EQ(loc.init_heading_step, 0.5236);
  EXPECT_EQ(loc.init_position_step, 1.0);
  EXPECT_EQ(loc.init_max_candidates, 100U);
  EXPECT_EQ(loc.init_refine_candidates, 3U);
  EXPECT_EQ(loc.init_max_refinements, 6U);
  EXPECT_EQ(loc.init_separation_distance, 0.25);
  EXPECT_EQ(loc.init_separation_angle, 0.1745);
  EXPECT_EQ(loc.init_uniqueness_ratio, 1.5);
  const mslam::LocalizationParameters d;
  EXPECT_EQ(loc.init_min_translation_information,
            d.init_min_translation_information);
  EXPECT_EQ(loc.init_min_rotation_information, d.init_min_rotation_information);
}

TEST_F(JsonConfigTest, TheInitialAlignmentKeysParse) {
  const auto loc = load("", "", R"(, "localization": {
      "init_coarse_resolution": 0.4, "init_coarse_max_points_per_voxel": 4,
      "init_coarse_gate": 2.0, "init_coarse_voxel": 0.2,
      "init_fine_gate": 0.4, "init_fine_voxel": 0.1,
      "init_reg_iterations": 12, "init_optimizer_iterations": 3,
      "init_heading_step": 0.3, "init_position_step": 0.75,
      "init_max_candidates": 50, "init_refine_candidates": 2,
      "init_max_refinements": 5, "init_separation_distance": 0.5,
      "init_separation_angle": 0.3, "init_uniqueness_ratio": 2.5,
      "init_min_translation_information": 0.1,
      "init_min_rotation_information": 0.2 })")
                       .localization;
  EXPECT_EQ(loc.init_coarse_resolution, 0.4);
  EXPECT_EQ(loc.init_coarse_max_points_per_voxel, 4U);
  EXPECT_EQ(loc.init_coarse_gate, 2.0);
  EXPECT_EQ(loc.init_coarse_voxel, 0.2);
  EXPECT_EQ(loc.init_fine_gate, 0.4);
  EXPECT_EQ(loc.init_fine_voxel, 0.1);
  EXPECT_EQ(loc.init_reg_iterations, 12U);
  EXPECT_EQ(loc.init_optimizer_iterations, 3U);
  EXPECT_EQ(loc.init_heading_step, 0.3);
  EXPECT_EQ(loc.init_position_step, 0.75);
  EXPECT_EQ(loc.init_max_candidates, 50U);
  EXPECT_EQ(loc.init_refine_candidates, 2U);
  EXPECT_EQ(loc.init_max_refinements, 5U);
  EXPECT_EQ(loc.init_separation_distance, 0.5);
  EXPECT_EQ(loc.init_separation_angle, 0.3);
  EXPECT_EQ(loc.init_uniqueness_ratio, 2.5);
  EXPECT_EQ(loc.init_min_translation_information, 0.1);
  EXPECT_EQ(loc.init_min_rotation_information, 0.2);
}

TEST_F(JsonConfigTest, TheInitialAlignmentKeysRejectBadValuesAndNameTheKey) {
  for (const char *bad :
       {R"("init_coarse_resolution": 0)", R"("init_coarse_resolution": -0.1)",
        R"("init_coarse_max_points_per_voxel": 0)", R"("init_coarse_gate": 0)",
        R"("init_coarse_voxel": 0)", R"("init_fine_gate": -1)",
        R"("init_fine_voxel": 0)", R"("init_reg_iterations": 0)",
        R"("init_optimizer_iterations": 0)", R"("init_heading_step": 0)",
        R"("init_position_step": -1)", R"("init_max_candidates": 0)",
        R"("init_refine_candidates": 0)", R"("init_max_refinements": 0)",
        R"("init_separation_distance": 0)", R"("init_separation_angle": 0)",
        R"("init_uniqueness_ratio": 0.9)",
        R"("init_min_translation_information": -0.1)",
        R"("init_min_rotation_information": -1)"}) {
    const std::string key =
        std::string(bad).substr(1, std::string(bad).find('"', 1) - 1);
    try {
      load("", "", std::string(R"(, "localization": { )") + bad + " }");
      FAIL() << "expected an error for " << bad;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find(key), std::string::npos)
          << bad << ": " << error.what();
    }
  }
}

TEST_F(JsonConfigTest, TheInitialAlignmentKeysRejectTheWrongType) {
  for (const char *bad :
       {R"("init_coarse_gate": "1")", R"("init_heading_step": "big")",
        R"("init_max_candidates": 2.5)", R"("init_max_candidates": -1)",
        R"("init_reg_iterations": "30")",
        R"("init_uniqueness_ratio": "high")"}) {
    EXPECT_THROW(
        load("", "", std::string(R"(, "localization": { )") + bad + " }"),
        std::runtime_error)
        << bad;
  }
}

TEST_F(JsonConfigTest, TheInitialAlignmentKeysHaveOrderingRules) {
  const auto fails = [&](const char *block, const char *key) {
    try {
      load("", "", std::string(R"(, "localization": { )") + block + " }");
      ADD_FAILURE() << "expected an error for " << block;
    } catch (const std::runtime_error &error) {
      EXPECT_NE(
          std::string(error.what()).find(std::string("localization.") + key),
          std::string::npos)
          << block << ": " << error.what();
    }
  };
  // Refining fewer candidates than are wanted could never succeed.
  fails(R"("init_refine_candidates": 4, "init_max_refinements": 3)",
        "init_max_refinements");
  // The fine stage uses the finer thinning.
  fails(R"("init_coarse_voxel": 0.1, "init_fine_voxel": 0.2)",
        "init_fine_voxel");
  // Equal values are fine.
  EXPECT_NO_THROW(load("", "", R"(, "localization": {
      "init_refine_candidates": 3, "init_max_refinements": 3,
      "init_coarse_voxel": 0.1, "init_fine_voxel": 0.1,
      "init_uniqueness_ratio": 1.0 })"));
}

TEST(ValidateLocalization, ChecksTheInitialAlignmentKeysOfAStruct) {
  mslam::SlamConfiguration config;
  EXPECT_NO_THROW(mslam::validateLocalization(config));
  auto bad = config;
  bad.localization.init_heading_step = std::nan("");
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
  bad = config;
  bad.localization.init_coarse_gate = std::numeric_limits<double>::infinity();
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
  bad = config;
  bad.localization.init_max_refinements = 1;
  bad.localization.init_refine_candidates = 2;
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
  bad = config;
  bad.localization.init_uniqueness_ratio = 0.5;
  EXPECT_THROW(mslam::validateLocalization(bad), std::runtime_error);
}

} // namespace
