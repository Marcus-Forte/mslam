// The localization start's map loader: the hash, the floor check, the file
// read, and the hint list.
#include "SyntheticScene.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/utils/FileHash.hh"

#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/NormalEstimator.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/slam/run/RunWriter.hh"

#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

std::span<const std::byte> bytesOf(const std::string &text) {
  return std::as_bytes(std::span<const char>(text.data(), text.size()));
}

// A scratch directory per test, removed afterwards.
class LoaderTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ =
        std::filesystem::temp_directory_path() /
        ("mslam_loader_" +
         std::string(
             ::testing::UnitTest::GetInstance()->current_test_info()->name()));
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }

  mslam::SlamConfiguration configFor(const std::filesystem::path &map) {
    mslam::SlamConfiguration config;
    config.mode = mslam::SlamMode::Localization;
    config.localization.map = map.string();
    config.map_parameters.resolution = 0.1F;
    config.map_parameters.max_points_per_voxel = 5;
    config.map_parameters.search_radius = 1;
    return config;
  }

  std::filesystem::path dir_;
};

mslam::PointCloud tilted(const mslam::PointCloud &cloud, double angle) {
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX()).toRotationMatrix();
  mslam::PointCloud out;
  for (const auto &point : cloud) {
    const Eigen::Vector3d p =
        rotation * Eigen::Vector3d(point.x, point.y, point.z);
    out.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                     static_cast<float>(p.z()), point.intensity);
  }
  return out;
}

TEST(Fnv1a64, MatchesTheReferenceVectors) {
  EXPECT_EQ(mslam::fnv1a64(bytesOf("")), 0xcbf29ce484222325ULL);
  EXPECT_EQ(mslam::fnv1a64(bytesOf("a")), 0xaf63dc4c8601ec8cULL);
  EXPECT_EQ(mslam::fnv1a64(bytesOf("foobar")), 0x85944171f73967e8ULL);
  // Calls chain over the pieces.
  EXPECT_EQ(mslam::fnv1a64(bytesOf("bar"), mslam::fnv1a64(bytesOf("foo"))),
            0x85944171f73967e8ULL);
}

TEST_F(LoaderTest, TheFileHashIsTheHashOfItsBytesAndSixteenHexDigits) {
  const auto path = dir_ / "bytes.bin";
  {
    std::ofstream file(path, std::ios::binary);
    file << "foobar";
  }
  EXPECT_EQ(mslam::fnv1a64HexOfFile(path), "85944171f73967e8");
  EXPECT_THROW(mslam::fnv1a64HexOfFile(dir_ / "missing.bin"),
               std::runtime_error);
}

TEST_F(LoaderTest, AFileLargerThanTheReadBufferHashesLikeItsBytes) {
  const auto path = dir_ / "big.bin";
  std::string bytes(200'000, '\0');
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    bytes[i] = static_cast<char>(i * 31U + 7U);
  }
  {
    std::ofstream file(path, std::ios::binary);
    file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  }
  char expected[17];
  std::snprintf(
      expected, sizeof expected, "%016llx",
      static_cast<unsigned long long>(mslam::fnv1a64(bytesOf(bytes))));
  EXPECT_EQ(mslam::fnv1a64HexOfFile(path), expected);
}

TEST(FloorCheck, ARoomIsZUpAndSaysNothing) {
  const auto check = mslam::checkFloorNormal(test::sampleRoom(400.0F, 1));
  EXPECT_GT(check.planar_voxels, 100U);
  EXPECT_GT(check.horizontal_voxels, 0U);
  EXPECT_LT(check.mean_tilt_deg, 1.0);
  EXPECT_FALSE(check.warning) << *check.warning;
}

TEST(FloorCheck, ATiltedMapWarns) {
  const auto check =
      mslam::checkFloorNormal(tilted(test::sampleRoom(400.0F, 1), 0.5));
  ASSERT_TRUE(check.warning);
  EXPECT_NE(check.warning->find("z-up"), std::string::npos) << *check.warning;
}

TEST(FloorCheck, AFewPointsSayNothing) {
  mslam::PointCloud few;
  for (int i = 0; i < 50; ++i) {
    few.emplace_back(0.01F * static_cast<float>(i), 0.0F, 0.0F, 1.0F);
  }
  const auto check = mslam::checkFloorNormal(few);
  EXPECT_FALSE(check.warning);
  EXPECT_FALSE(mslam::checkFloorNormal({}).warning);
}

TEST(FloorCheck, WallsOnlyWarn) {
  // A scene with no horizontal surface at all: no floor to speak of.
  mslam::PointCloud walls;
  for (const auto &point : test::sampleRoom(400.0F, 1)) {
    if (point.z > -0.99F) {
      walls.push_back(point);
    }
  }
  const auto check = mslam::checkFloorNormal(walls);
  ASSERT_TRUE(check.warning);
}

TEST_F(LoaderTest, ALoadedMapIsReadyForAStartWithItsPathHashAndHint) {
  const auto path = dir_ / "room.ply";
  const auto config0 = configFor(path);
  mslam::writePlyPointCloud(
      path, test::sampleRoom(400.0F, 1),
      mslam::mapProvenanceComments(config0, "rec.pbscan", "cfg.jsonc"));
  auto config = config0;
  config.localization.initial_pose = {1.0, 2.0, 0.5, 0.3};
  config.localization.initial_position_sigma = 0.7;
  config.localization.initial_heading_sigma = 0.2;

  auto loaded = mslam::loadLocalizationMap(config, *silentLogger());
  EXPECT_GT(loaded.points_read, 0U);
  EXPECT_EQ(loaded.start.map_path, path.string());
  EXPECT_EQ(loaded.start.map_hash, mslam::fnv1a64HexOfFile(path));
  EXPECT_EQ(loaded.start.aligner, nullptr);
  ASSERT_EQ(loaded.start.hints.size(), 1U);
  EXPECT_EQ(loaded.start.hints[0].pose.x, 1.0);
  EXPECT_EQ(loaded.start.hints[0].pose.heading, 0.3);
  EXPECT_EQ(loaded.start.hints[0].position_sigma, 0.7);
  EXPECT_EQ(loaded.start.hints[0].heading_sigma, 0.2);
  EXPECT_TRUE(loaded.start.map.hasCoarseMap());
  EXPECT_GT(loaded.start.map.statistics().points_kept, 0U);
  EXPECT_FALSE(loaded.start.map.chunks().empty());
  EXPECT_TRUE(loaded.warnings.empty());
  // The map is the frozen fine map the Slam registers in.
  EXPECT_EQ(loaded.start.map.registrationMap().get(), &loaded.start.map.map());
}

TEST_F(LoaderTest, TheLoaderWarnsAboutAMapThatIsNotZUpAndOfOtherSettings) {
  const auto path = dir_ / "tilted.ply";
  auto config = configFor(path);
  mslam::writePlyPointCloud(
      path, tilted(test::sampleRoom(400.0F, 1), 0.5),
      mslam::mapProvenanceComments(config, "rec.pbscan", "cfg.jsonc"));
  const auto loaded = mslam::loadLocalizationMap(config, *silentLogger());
  ASSERT_FALSE(loaded.warnings.empty());
  EXPECT_TRUE(loaded.floor.warning);
  // A warning only: the map is built.
  EXPECT_GT(loaded.start.map.statistics().points_kept, 0U);

  // A different voxel size than the one the map was made with is a provenance
  // warning too (and also only a warning).
  config.map_parameters.resolution = 0.2F;
  const auto other = mslam::loadLocalizationMap(config, *silentLogger());
  EXPECT_GT(other.warnings.size(), 0U);
}

TEST_F(LoaderTest, AnUnreadableOrEmptyMapIsAnErrorNamingTheFile) {
  EXPECT_THROW(mslam::loadLocalizationMap(configFor(dir_ / "missing.ply"),
                                          *silentLogger()),
               std::runtime_error);
  try {
    mslam::loadLocalizationMap(configFor(dir_ / "missing.ply"),
                               *silentLogger());
  } catch (const std::exception &error) {
    EXPECT_NE(std::string(error.what()).find("missing.ply"), std::string::npos)
        << error.what();
  }
  const auto empty = dir_ / "empty.ply";
  mslam::writePlyPointCloud(empty, mslam::PointCloud{}, {});
  EXPECT_THROW(mslam::loadLocalizationMap(configFor(empty), *silentLogger()),
               std::runtime_error);
  EXPECT_THROW(mslam::loadLocalizationMap(configFor(""), *silentLogger()),
               std::runtime_error);
}

TEST_F(LoaderTest, ARunFolderLoadsAsItsMap) {
  mslam::RunData run;
  run.trajectory = {{1, Eigen::Affine3d::Identity()}};
  run.has_map = true;
  run.map = {
      std::make_shared<const mslam::PointCloud>(test::sampleRoom(400.0F, 1))};
  const auto folder = dir_ / "run";
  {
    mslam::RunWriter writer(folder);
    writer.save(run);
  }
  const auto from_folder =
      mslam::loadLocalizationMap(configFor(folder), *silentLogger());
  const auto from_ply = mslam::loadLocalizationMap(
      configFor(folder / "map.ply"), *silentLogger());
  EXPECT_EQ(from_folder.start.map_path, (folder / "map.ply").string());
  EXPECT_EQ(from_folder.start.map_hash, from_ply.start.map_hash);
  EXPECT_EQ(from_folder.points_read, from_ply.points_read);
  EXPECT_EQ(from_folder.start.map.statistics().points_kept,
            from_ply.start.map.statistics().points_kept);
}

// A map file as writeMapFile() makes it with @p config.
void writeMapOf(const std::filesystem::path &path,
                const mslam::SlamConfiguration &config,
                const mslam::PointCloud &cloud) {
  const std::vector<std::shared_ptr<const mslam::PointCloud>> chunks = {
      std::make_shared<const mslam::PointCloud>(cloud)};
  std::ofstream file(path, std::ios::binary);
  mslam::writeMapFile(
      file, path.string(), chunks, config.map_parameters,
      mslam::mapProvenanceComments(config, "rec.pbscan", "cfg.jsonc"));
}

// How many of the loaded map's points have a stored normal.
std::size_t storedNormals(const mslam::LoadedLocalizationMap &loaded) {
  std::size_t stored = 0;
  for (const auto &chunk : loaded.start.map.chunks()) {
    for (const auto &point : *chunk) {
      stored +=
          loaded.start.map.map().getClosestNeighbor(point).normal.isZero(0.0F)
              ? 0U
              : 1U;
    }
  }
  return stored;
}

TEST_F(LoaderTest, AMapFilesNormalsAreThoseTheLoadedMapWouldCompute) {
  const auto path = dir_ / "room.ply";
  const auto config = configFor(path);
  // Two far points: a normal from fewer than 5 neighbours is not stored.
  mslam::PointCloud cloud = test::sampleRoom(400.0F, 1);
  cloud.emplace_back(20.0F, 20.0F, 20.0F, 1.0F);
  cloud.emplace_back(20.01F, 20.0F, 20.0F, 1.0F);
  writeMapOf(path, config, cloud);
  const auto with = mslam::loadLocalizationMap(config, *silentLogger());

  // The same points, without normals.
  const auto plain = dir_ / "plain.ply";
  mslam::writePlyPointCloud(plain, mslam::readPlyPointCloud(path));
  const auto without =
      mslam::loadLocalizationMap(configFor(plain), *silentLogger());
  EXPECT_EQ(storedNormals(without), 0U);

  std::size_t complete = 0;
  for (const auto &chunk : with.start.map.chunks()) {
    for (const auto &point : *chunk) {
      const Eigen::Vector3f stored =
          with.start.map.map().getClosestNeighbor(point).normal;
      const auto estimate =
          mslam::NormalEstimator::estimate(without.start.map.map(), point);
      if (estimate.complete) {
        ++complete;
        ASSERT_EQ(std::memcmp(stored.data(), estimate.normal.data(),
                              sizeof(float) * 3),
                  0);
      } else {
        ASSERT_TRUE(stored.isZero(0.0F));
      }
    }
  }
  EXPECT_GT(complete, 1000U);
  EXPECT_LT(complete, with.start.map.statistics().points_kept);
}

TEST_F(LoaderTest, NormalsMadeWithOtherSettingsAreNotTaken) {
  const auto path = dir_ / "room.ply";
  const auto config = configFor(path);
  writeMapOf(path, config, test::sampleRoom(400.0F, 1));
  EXPECT_GT(storedNormals(mslam::loadLocalizationMap(config, *silentLogger())),
            0U);

  auto resolution = config;
  resolution.map_parameters.resolution = 0.2F;
  auto per_voxel = config;
  per_voxel.map_parameters.max_points_per_voxel = 8;
  auto radius = config;
  radius.map_parameters.search_radius = 2;
  for (const auto &other : {resolution, per_voxel, radius}) {
    EXPECT_EQ(storedNormals(mslam::loadLocalizationMap(other, *silentLogger())),
              0U);
  }
}

TEST_F(LoaderTest, NormalsOfAnotherProgramsFileAreNotTaken) {
  const auto path = dir_ / "foreign.ply";
  const mslam::PointCloud room = test::sampleRoom(400.0F, 1);
  const std::vector<std::shared_ptr<const mslam::PointCloud>> chunks = {
      std::make_shared<const mslam::PointCloud>(room)};
  {
    std::ofstream file(path, std::ios::binary);
    mslam::writePlyPointCloud(
        file, chunks, {},
        std::vector<Eigen::Vector3f>(room.size(), Eigen::Vector3f::UnitZ()));
  }
  EXPECT_EQ(storedNormals(
                mslam::loadLocalizationMap(configFor(path), *silentLogger())),
            0U);
}

TEST_F(LoaderTest, NormalsAreNotTakenOnceTheFileNoLongerMatchesItsHash) {
  const auto path = dir_ / "room.ply";
  const auto config = configFor(path);
  writeMapOf(path, config, test::sampleRoom(400.0F, 1));
  const auto written = mslam::readPlyPointCloudWithComments(path);

  // The file written again, as a program that edits it would.
  const auto storedAfter = [&](const mslam::PointCloud &points,
                               const std::vector<std::string> &comments,
                               const std::vector<Eigen::Vector3f> &normals) {
    const std::vector<std::shared_ptr<const mslam::PointCloud>> chunks = {
        std::make_shared<const mslam::PointCloud>(points)};
    {
      std::ofstream file(path, std::ios::binary | std::ios::trunc);
      mslam::writePlyPointCloud(file, chunks, comments, normals);
    }
    return storedNormals(mslam::loadLocalizationMap(config, *silentLogger()));
  };
  const auto startsWith = [](const char *key) {
    return [key](const std::string &line) {
      return line.starts_with(std::string("mslam ") + key + " = ");
    };
  };

  EXPECT_GT(storedAfter(written.cloud, written.comments, written.normals), 0U);

  // Turned points, the header and the normals as they were.
  EXPECT_EQ(storedAfter(tilted(written.cloud, 0.5), written.comments,
                        written.normals),
            0U);

  auto normals = written.normals;
  normals[0].x() += 0.5F;
  EXPECT_EQ(storedAfter(written.cloud, written.comments, normals), 0U);

  auto unhashed = written.comments;
  ASSERT_EQ(std::erase_if(unhashed, startsWith("normals.hash")), 1U);
  EXPECT_EQ(storedAfter(written.cloud, unhashed, written.normals), 0U);

  auto older = written.comments;
  ASSERT_EQ(std::erase_if(older, startsWith("normals.version")), 1U);
  older.push_back(mslam::provenanceLine("normals.version", "0"));
  EXPECT_EQ(storedAfter(written.cloud, older, written.normals), 0U);
}

TEST(StartHints, AreTheConfigsPoseWithItsTwoSigmas) {
  mslam::LocalizationParameters parameters;
  parameters.initial_pose = {4.0, -2.0, 0.25, 1.5};
  parameters.initial_position_sigma = 0.9;
  parameters.initial_heading_sigma = 0.4;
  const auto hints = mslam::startHints(parameters);
  ASSERT_EQ(hints.size(), 1U);
  EXPECT_EQ(hints[0].pose.x, 4.0);
  EXPECT_EQ(hints[0].pose.y, -2.0);
  EXPECT_EQ(hints[0].pose.z, 0.25);
  EXPECT_EQ(hints[0].pose.heading, 1.5);
  EXPECT_EQ(hints[0].position_sigma, 0.9);
  EXPECT_EQ(hints[0].heading_sigma, 0.4);
  EXPECT_TRUE(mslam::isValidHint(hints[0]));
  // The default config gives the default hint, valid.
  EXPECT_TRUE(mslam::isValidHint(
      mslam::startHints(mslam::LocalizationParameters{})[0]));
}

} // namespace
