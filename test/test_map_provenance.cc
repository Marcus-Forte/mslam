#include "mslam/slam/MapProvenance.hh"

#include "mslam/slam/PointCloudIO.hh"

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using mslam::SlamConfiguration;
using mslam::SlamStrategy;

SlamConfiguration makeConfig() {
  SlamConfiguration config;
  config.map_parameters.resolution = 0.1F;
  config.map_parameters.max_points_per_voxel = 5;
  config.preprocessor.voxel_size = 0.05F;
  config.preprocessor.min_distance_to_center = 1.0F;
  config.preprocessor.min_intensity = 50.0F;
  config.preprocessor.points_per_second = 200000;
  config.preprocessor.deskew = true;
  config.preprocessor.deskew_translation = true;
  return config;
}

bool has(const std::vector<std::string> &lines, const std::string &line) {
  return std::find(lines.begin(), lines.end(), line) != lines.end();
}

// The comments of `config` with `key` set to `value`.
std::vector<std::string> withValue(const std::vector<std::string> &comments,
                                   const std::string &key,
                                   const std::string &value) {
  std::vector<std::string> out = comments;
  const std::string prefix = "mslam " + key + " = ";
  bool found = false;
  for (auto &line : out) {
    if (line.starts_with(prefix)) {
      line = prefix + value;
      found = true;
    }
  }
  EXPECT_TRUE(found) << key;
  return out;
}

} // namespace

TEST(MapProvenanceComments, OdometryMapsAreInTheOdomFrame) {
  auto config = makeConfig();
  config.strategy = SlamStrategy::Odometry;
  const auto lines =
      mslam::mapProvenanceComments(config, "rec.pbscan", "config/mslam.jsonc");
  EXPECT_EQ(lines.front(), "mslam format_version = 1");
  EXPECT_TRUE(has(lines, "mslam strategy = odometry"));
  EXPECT_TRUE(has(lines, "mslam frame = odom"));
  EXPECT_TRUE(has(lines, "mslam map.resolution = 0.1"));
  EXPECT_TRUE(has(lines, "mslam map.max_points_per_voxel = 5"));
  EXPECT_TRUE(has(lines, "mslam map.search_radius = 1"));
  EXPECT_TRUE(has(lines, "mslam normals.version = 1"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.voxel_size = 0.05"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.downsample_filter = voxel_grid"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.min_distance_to_center = 1"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.min_intensity = 50"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.points_per_second = 200000"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.deskew = true"));
  EXPECT_TRUE(has(lines, "mslam preprocessor.deskew_translation = true"));
  EXPECT_TRUE(has(lines, "mslam recording = rec.pbscan"));
  EXPECT_TRUE(has(lines, "mslam config = config/mslam.jsonc"));
}

TEST(MapProvenanceComments, PoseGraphMapsAreInTheMapFrame) {
  auto config = makeConfig();
  config.strategy = SlamStrategy::PoseGraph;
  const auto lines = mslam::mapProvenanceComments(config, "rec.pbscan", "c");
  EXPECT_TRUE(has(lines, "mslam strategy = pose_graph"));
  EXPECT_TRUE(has(lines, "mslam frame = map"));
}

TEST(MapProvenanceComments, EmptyFreeTextIsWrittenAsUnknown) {
  const auto lines = mslam::mapProvenanceComments(makeConfig(), "", "");
  EXPECT_TRUE(has(lines, "mslam recording = unknown"));
  EXPECT_TRUE(has(lines, "mslam config = unknown"));
}

TEST(MapProvenanceComments, EveryLineIsAcceptedAsAPlyComment) {
  const auto lines = mslam::mapProvenanceComments(makeConfig(), "a b", "c d");
  const auto path = std::filesystem::temp_directory_path() /
                    ("mslam_provenance_" + std::to_string(::getpid()) + ".ply");
  mslam::writePlyPointCloud(path, mslam::PointCloud{mslam::Point(1, 2, 3)},
                            lines);
  const auto file = mslam::readPlyPointCloudWithComments(path);
  std::filesystem::remove(path);
  EXPECT_EQ(file.comments, lines);
  EXPECT_EQ(file.cloud.size(), 1U);
}

TEST(MapProvenanceWarnings, AMatchingConfigurationWarnsOfNothing) {
  const auto config = makeConfig();
  const auto lines = mslam::mapProvenanceComments(config, "r", "c");
  EXPECT_TRUE(mslam::mapProvenanceWarnings(lines, config).empty());
}

TEST(MapProvenanceWarnings, NoMslamCommentsMeansNoWarnings) {
  const std::vector<std::string> none;
  EXPECT_TRUE(mslam::mapProvenanceWarnings(none, makeConfig()).empty());
  const std::vector<std::string> foreign = {"Created by CloudCompare",
                                            "mslamish = 1", "mslam"};
  EXPECT_TRUE(mslam::mapProvenanceWarnings(foreign, makeConfig()).empty());
}

TEST(MapProvenanceWarnings, EachMismatchGetsOneLineNamingTheKey) {
  const auto config = makeConfig();
  const auto lines = mslam::mapProvenanceComments(config, "r", "c");
  const struct {
    const char *key;
    const char *other;
  } cases[] = {
      {"map.resolution", "0.2"},
      {"map.max_points_per_voxel", "8"},
      {"preprocessor.voxel_size", "0.1"},
      {"preprocessor.downsample_filter", "voxel_hash"},
      {"preprocessor.min_distance_to_center", "0.5"},
      {"preprocessor.min_intensity", "0"},
      {"preprocessor.deskew", "false"},
      {"preprocessor.deskew_translation", "false"},
  };
  for (const auto &mismatch : cases) {
    const auto warnings = mslam::mapProvenanceWarnings(
        withValue(lines, mismatch.key, mismatch.other), config);
    ASSERT_EQ(warnings.size(), 1U) << mismatch.key;
    EXPECT_NE(warnings[0].find(mismatch.key), std::string::npos) << warnings[0];
    EXPECT_NE(warnings[0].find(mismatch.other), std::string::npos)
        << warnings[0];
  }
}

TEST(MapProvenanceWarnings, SeveralMismatchesGiveSeveralLines) {
  const auto config = makeConfig();
  auto lines = mslam::mapProvenanceComments(config, "r", "c");
  lines = withValue(lines, "map.resolution", "0.3");
  lines = withValue(lines, "preprocessor.min_intensity", "10");
  EXPECT_EQ(mslam::mapProvenanceWarnings(lines, config).size(), 2U);
}

TEST(MapProvenanceWarnings, NumbersMatchByValueNotByText) {
  const auto config = makeConfig();
  auto lines = mslam::mapProvenanceComments(config, "r", "c");
  lines = withValue(lines, "map.resolution", "0.10");
  lines = withValue(lines, "preprocessor.min_intensity", "5e1");
  EXPECT_TRUE(mslam::mapProvenanceWarnings(lines, config).empty());
}

TEST(MapProvenanceWarnings, SettingsThatDoNotShapeThePointsAreNotCompared) {
  const auto config = makeConfig();
  auto lines =
      mslam::mapProvenanceComments(config, "other.pbscan", "other.json");
  lines = withValue(lines, "preprocessor.points_per_second", "1");
  lines = withValue(lines, "strategy", "odometry");
  lines = withValue(lines, "frame", "odom");
  lines = withValue(lines, "map.search_radius", "4");
  lines = withValue(lines, "normals.version", "0");
  EXPECT_TRUE(mslam::mapProvenanceWarnings(lines, config).empty());
}

TEST(MapProvenanceWarnings, AKeyTheMapDoesNotCarryIsNotCompared) {
  // What dense_cloud writes: no map.* keys.
  const auto config = makeConfig();
  const std::vector<std::string> dense = {
      mslam::provenanceLine("format_version", "1"),
      mslam::provenanceLine("source", "dense_cloud"),
      mslam::provenanceLine("preprocessor.min_intensity", "50"),
  };
  EXPECT_TRUE(mslam::mapProvenanceWarnings(dense, config).empty());
  auto other = config;
  other.preprocessor.min_intensity = 0.0F;
  EXPECT_EQ(mslam::mapProvenanceWarnings(dense, other).size(), 1U);
}

TEST(MapProvenanceWarnings, AnUnknownFormatVersionIsReportedNotGuessed) {
  const auto config = makeConfig();
  auto lines = mslam::mapProvenanceComments(config, "r", "c");
  lines = withValue(lines, "format_version", "7");
  lines = withValue(lines, "map.resolution", "9"); // not compared then
  const auto warnings = mslam::mapProvenanceWarnings(lines, config);
  ASSERT_EQ(warnings.size(), 1U);
  EXPECT_NE(warnings[0].find("7"), std::string::npos);
}

TEST(MapNormalsFit, OnlyTheSameSettingsFit) {
  const auto config = makeConfig();
  const std::vector<std::shared_ptr<const mslam::PointCloud>> points = {
      std::make_shared<const mslam::PointCloud>(
          mslam::PointCloud{{1.0F, 2.0F, 3.0F, 4.0F}})};
  const std::vector<Eigen::Vector3f> normals = {Eigen::Vector3f::UnitZ()};
  const auto fits = [&](const std::vector<std::string> &comments) {
    return mslam::mapNormalsFit(comments, config, points, normals);
  };
  auto lines = mslam::mapProvenanceComments(config, "r", "c");
  EXPECT_FALSE(fits(lines)); // no hash
  lines.push_back(mslam::provenanceLine(
      "normals.hash", mslam::mapNormalsHash(points, normals)));
  EXPECT_TRUE(fits(lines));
  // What does not shape the normals does not matter.
  EXPECT_TRUE(fits(withValue(lines, "preprocessor.min_intensity", "0")));
  // Other normals than those hashed.
  EXPECT_FALSE(mslam::mapNormalsFit(
      lines, config, points,
      std::vector<Eigen::Vector3f>{Eigen::Vector3f::UnitX()}));

  const struct {
    const char *key;
    const char *other;
  } cases[] = {
      {"map.resolution", "0.2"},  {"map.max_points_per_voxel", "8"},
      {"map.search_radius", "2"}, {"normals.version", "0"},
      {"format_version", "2"},    {"normals.hash", "fnv1a64:0"},
  };
  for (const auto &mismatch : cases) {
    EXPECT_FALSE(fits(withValue(lines, mismatch.key, mismatch.other)))
        << mismatch.key;
    auto without = lines;
    std::erase_if(without, [&mismatch](const std::string &line) {
      return line.starts_with(std::string("mslam ") + mismatch.key + " = ");
    });
    EXPECT_FALSE(fits(without)) << mismatch.key;
  }
  EXPECT_FALSE(fits({}));
}

TEST(MapProvenanceLine, HasTheDocumentedShape) {
  EXPECT_EQ(mslam::provenanceLine("a.b", "c d"), "mslam a.b = c d");
  EXPECT_EQ(mslam::provenanceFloat(0.1F), "0.1");
  EXPECT_EQ(mslam::provenanceFloat(50.0F), "50");
  EXPECT_EQ(mslam::provenanceInteger(200000), "200000");
}
