#include "mslam/map/LocalizationMap.hh"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <random>
#include <stdexcept>
#include <vector>

using namespace mslam;

namespace {

using SharedCloud = std::shared_ptr<const PointCloud>;

// `count` pseudo-random points in a box of side `extent`, deterministic.
SharedCloud randomCloud(std::size_t count, float extent, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> coordinate(0.0F, extent);
  auto cloud = std::make_shared<PointCloud>();
  for (std::size_t i = 0; i < count; ++i) {
    cloud->emplace_back(coordinate(rng), coordinate(rng), coordinate(rng),
                        static_cast<float>(i));
  }
  return cloud;
}

bool sameBytes(const PointCloud &a, const PointCloud &b) {
  return a.size() == b.size() &&
         std::memcmp(a.data(), b.data(), a.size() * sizeof(Point)) == 0;
}

PointCloud concatenated(const std::vector<SharedCloud> &clouds) {
  PointCloud all;
  for (const auto &cloud : clouds) {
    all.insert(all.end(), cloud->begin(), cloud->end());
  }
  return all;
}

PointCloud flattened(const std::vector<SharedCloud> &chunks) {
  return concatenated(chunks);
}

const LocalizationMapParameters kParameters{0.5F, 3, 2};

} // namespace

TEST(LocalizationMap, ListOrderEqualsOneAddScanOfTheConcatenation) {
  // Dense enough that voxels fill up (3 points per voxel) across the clouds.
  const std::vector<SharedCloud> clouds = {
      randomCloud(6000, 4.0F, 1), randomCloud(5000, 4.0F, 2),
      std::make_shared<PointCloud>(), randomCloud(4000, 4.0F, 3)};

  VoxelHashMap reference(kParameters.voxel_size,
                         kParameters.max_points_per_voxel);
  reference.setNumAdjacentVoxelSearch(kParameters.search_radius);
  const PointCloud kept_by_reference = reference.addScan(concatenated(clouds));
  ASSERT_LT(kept_by_reference.size(), 15000U); // some were refused

  for (const bool startup : {true, false}) {
    const auto frozen = startup
                            ? LocalizationMap::forStartup(clouds, kParameters)
                            : LocalizationMap::forSwitch(clouds, kParameters);
    EXPECT_EQ(frozen.statistics().points_read, 15000U);
    EXPECT_EQ(frozen.statistics().points_kept, kept_by_reference.size());
    EXPECT_EQ(frozen.statistics().voxels, reference.size());

    // The same points in the same voxels, in the same order.
    const auto &map = dynamic_cast<const VoxelHashMap &>(frozen.map());
    EXPECT_TRUE(map.isFrozen());
    EXPECT_EQ(map.numAdjacentVoxelSearch(), kParameters.search_radius);
    EXPECT_EQ(map.voxelSize(), kParameters.voxel_size);
    EXPECT_TRUE(sameBytes(map.getPointCloudRepresentation(),
                          reference.getPointCloudRepresentation()));
    // And the searches answer the same.
    std::mt19937 rng(11);
    std::uniform_real_distribution<float> coordinate(-0.5F, 4.5F);
    for (int i = 0; i < 300; ++i) {
      const Point query(coordinate(rng), coordinate(rng), coordinate(rng));
      const auto a = map.getClosestNeighbor(query);
      const auto b = reference.getClosestNeighbor(query);
      EXPECT_EQ(a.squared_distance, b.squared_distance);
      EXPECT_EQ(a.point.x, b.point.x);
    }
  }
}

TEST(LocalizationMap, StartupChunksAreTheKeptPointsInOrderInBoundedChunks) {
  // 200k points over a small box: far more than 65536 are kept, and the last
  // chunk is partial.
  const std::vector<SharedCloud> clouds = {randomCloud(120000, 20.0F, 5),
                                           randomCloud(80000, 20.0F, 6)};
  const LocalizationMapParameters parameters{0.5F, 6, 1};
  VoxelHashMap reference(parameters.voxel_size,
                         parameters.max_points_per_voxel);
  const PointCloud kept = reference.addScan(concatenated(clouds));
  ASSERT_GT(kept.size(), 2 * LocalizationMap::kMaxChunkPoints);

  const auto frozen = LocalizationMap::forStartup(clouds, parameters);
  const auto &chunks = frozen.chunks();
  ASSERT_EQ(chunks.size(),
            (kept.size() + LocalizationMap::kMaxChunkPoints - 1) /
                LocalizationMap::kMaxChunkPoints);
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    ASSERT_TRUE(chunks[i]);
    EXPECT_LE(chunks[i]->size(), LocalizationMap::kMaxChunkPoints);
    if (i + 1 < chunks.size()) {
      EXPECT_EQ(chunks[i]->size(), LocalizationMap::kMaxChunkPoints);
    }
    EXPECT_FALSE(chunks[i]->empty());
  }
  EXPECT_TRUE(sameBytes(flattened(chunks), kept));
  EXPECT_EQ(frozen.statistics().points_kept, kept.size());
  EXPECT_GE(frozen.statistics().chunk_bytes, kept.size() * sizeof(Point));
}

TEST(LocalizationMap, AStartupBuildDropsItsReferenceToTheInput) {
  std::vector<SharedCloud> clouds = {randomCloud(1000, 5.0F, 1),
                                     randomCloud(1000, 5.0F, 2)};
  const std::vector<SharedCloud> mine = clouds; // the caller's own references
  ASSERT_EQ(mine[0].use_count(), 2);
  const auto frozen =
      LocalizationMap::forStartup(std::move(clouds), kParameters);
  // The build received the pointers by value and let go of them.
  EXPECT_EQ(mine[0].use_count(), 1);
  EXPECT_EQ(mine[1].use_count(), 1);
  // The published chunks are new clouds, not the input.
  for (const auto &chunk : frozen.chunks()) {
    for (const auto &input : mine) {
      EXPECT_NE(chunk.get(), input.get());
    }
  }
}

TEST(LocalizationMap, ASwitchBuildPublishesNothingAndKeepsNoReference) {
  const std::vector<SharedCloud> clouds = {randomCloud(2000, 5.0F, 1),
                                           randomCloud(2000, 5.0F, 2)};
  ASSERT_EQ(clouds[0].use_count(), 1);
  const auto frozen =
      LocalizationMap::forSwitch(clouds, kParameters); // a copy goes in
  EXPECT_TRUE(frozen.chunks().empty());
  EXPECT_EQ(frozen.statistics().chunk_bytes, 0U);
  EXPECT_EQ(clouds[0].use_count(), 1);
  EXPECT_EQ(clouds[1].use_count(), 1);
  EXPECT_GT(frozen.statistics().points_kept, 0U);
}

TEST(LocalizationMap, AnEmptyResultIsRefused) {
  EXPECT_THROW(LocalizationMap::forStartup({}, kParameters),
               std::invalid_argument);
  EXPECT_THROW(LocalizationMap::forSwitch({}, kParameters),
               std::invalid_argument);
  const std::vector<SharedCloud> only_empty = {std::make_shared<PointCloud>(),
                                               nullptr};
  EXPECT_THROW(LocalizationMap::forStartup(only_empty, kParameters),
               std::invalid_argument);
  // No point can be kept without a slot per voxel.
  LocalizationMapParameters no_slots = kParameters;
  no_slots.max_points_per_voxel = 0;
  EXPECT_THROW(
      LocalizationMap::forStartup({randomCloud(10, 1.0F, 1)}, no_slots),
      std::invalid_argument);
}

TEST(LocalizationMap, BadParametersAreRefused) {
  const std::vector<SharedCloud> clouds = {randomCloud(10, 1.0F, 1)};
  LocalizationMapParameters bad = kParameters;
  bad.voxel_size = 0.0F;
  EXPECT_THROW(LocalizationMap::forStartup(clouds, bad), std::invalid_argument);
  bad.voxel_size = std::nanf("");
  EXPECT_THROW(LocalizationMap::forStartup(clouds, bad), std::invalid_argument);
  bad = kParameters;
  bad.search_radius = VoxelHashMap::kMaxAdjacentVoxels + 1;
  EXPECT_THROW(LocalizationMap::forSwitch(clouds, bad), std::invalid_argument);
  bad.search_radius = -1;
  EXPECT_THROW(LocalizationMap::forSwitch(clouds, bad), std::invalid_argument);
}

TEST(LocalizationMap, StatisticsDescribeTheBuild) {
  auto cloud = std::make_shared<PointCloud>();
  cloud->emplace_back(-1.0F, 2.0F, 3.0F);
  cloud->emplace_back(4.0F, -5.0F, 0.5F);
  cloud->emplace_back(0.0F, 0.0F, 9.0F);
  // Same voxel as the first one, refused with one point per voxel.
  cloud->emplace_back(-1.0F, 2.0F, 3.0F);
  const auto frozen = LocalizationMap::forStartup(
      {cloud}, LocalizationMapParameters{1.0F, 1, 1});

  const auto &statistics = frozen.statistics();
  EXPECT_EQ(statistics.points_read, 4U);
  EXPECT_EQ(statistics.points_kept, 3U);
  EXPECT_EQ(statistics.voxels, 3U);
  EXPECT_EQ(statistics.bounds_min, (std::array<float, 3>{-1.0F, -5.0F, 0.5F}));
  EXPECT_EQ(statistics.bounds_max, (std::array<float, 3>{4.0F, 2.0F, 9.0F}));
  EXPECT_GE(statistics.pool_bytes, 3U * sizeof(Point));
  EXPECT_GT(statistics.table_bytes, 0U);
  EXPECT_EQ(statistics.chunk_bytes, 3U * sizeof(Point));
}

TEST(LocalizationMap, TheMapIsFrozenAndKeepsItsVersion) {
  const auto frozen =
      LocalizationMap::forStartup({randomCloud(500, 3.0F, 1)}, kParameters);
  const auto shared = frozen.sharedMap();
  ASSERT_TRUE(shared->isFrozen());
  const auto version = shared->contentVersion();
  ASSERT_TRUE(version.has_value());
  EXPECT_EQ(frozen.map().contentVersion(), version);
  (void)shared->getPointCloudRepresentation();
  EXPECT_EQ(frozen.map().contentVersion(), version);
  // The const view cannot be written; the underlying map refuses it too.
  auto &writable = const_cast<VoxelHashMap &>(*shared);
  EXPECT_THROW(writable.addScan(*randomCloud(5, 3.0F, 9)), std::logic_error);
  EXPECT_THROW(writable.clear(), std::logic_error);
  EXPECT_EQ(frozen.map().contentVersion(), version);
}

TEST(LocalizationMap, ReleaseForMappingReturnsAWritableMapWithTheSameVersion) {
  auto frozen =
      LocalizationMap::forStartup({randomCloud(500, 3.0F, 1)}, kParameters);
  const auto version = frozen.map().contentVersion();
  const std::size_t kept = frozen.statistics().points_kept;
  ASSERT_TRUE(frozen.holdsMap());

  const std::shared_ptr<VoxelHashMap> map = frozen.releaseForMapping();
  ASSERT_TRUE(map);
  EXPECT_FALSE(map->isFrozen());
  EXPECT_EQ(map->contentVersion(), version);
  EXPECT_EQ(map->getPointCloudRepresentation().size(), kept);
  // Writable now, and the version moves with a real change.
  const auto added = map->addScan(PointCloud{Point(10.0F, 10.0F, 10.0F)});
  EXPECT_EQ(added.size(), 1U);
  EXPECT_NE(map->contentVersion(), version);
  EXPECT_NO_THROW(map->setNumAdjacentVoxelSearch(1));

  // The LocalizationMap lets go of everything.
  EXPECT_FALSE(frozen.holdsMap());
  EXPECT_THROW(frozen.map(), std::logic_error);
  EXPECT_THROW(frozen.sharedMap(), std::logic_error);
  EXPECT_THROW(frozen.releaseForMapping(), std::logic_error);
  EXPECT_TRUE(frozen.chunks().empty());
  EXPECT_EQ(frozen.statistics().chunk_bytes, 0U);
  EXPECT_EQ(map.use_count(), 1);
}

TEST(LocalizationMap, IsMovable) {
  auto first =
      LocalizationMap::forSwitch({randomCloud(200, 2.0F, 4)}, kParameters);
  const auto version = first.map().contentVersion();
  LocalizationMap second = std::move(first);
  EXPECT_TRUE(second.holdsMap());
  EXPECT_EQ(second.map().contentVersion(), version);
}

// --- the coarse map (Step 4b) ---------------------------------------------

namespace {

LocalizationMapParameters withCoarse(float voxel, std::size_t points,
                                     int radius) {
  LocalizationMapParameters parameters = kParameters;
  parameters.coarse = CoarseMapParameters{voxel, points, radius};
  return parameters;
}

} // namespace

TEST(LocalizationMapCoarse,
     EqualsOneAddScanOfTheConcatenationWithTheCoarseSpec) {
  const std::vector<SharedCloud> clouds = {
      randomCloud(6000, 4.0F, 1), randomCloud(5000, 4.0F, 2),
      std::make_shared<PointCloud>(), randomCloud(4000, 4.0F, 3)};
  const auto parameters = withCoarse(1.0F, 4, 2);

  VoxelHashMap reference(1.0F, 4);
  reference.setNumAdjacentVoxelSearch(2);
  const PointCloud kept = reference.addScan(concatenated(clouds));
  ASSERT_LT(kept.size(), 15000U); // the first 4 points of a voxel only

  for (const bool startup : {true, false}) {
    const auto frozen = startup
                            ? LocalizationMap::forStartup(clouds, parameters)
                            : LocalizationMap::forSwitch(clouds, parameters);
    ASSERT_TRUE(frozen.hasCoarseMap());
    const VoxelHashMap &coarse = frozen.coarseMap();
    EXPECT_TRUE(coarse.isFrozen());
    EXPECT_EQ(coarse.voxelSize(), 1.0F);
    EXPECT_EQ(coarse.numAdjacentVoxelSearch(), 2);
    EXPECT_TRUE(sameBytes(coarse.getPointCloudRepresentation(),
                          reference.getPointCloudRepresentation()));
    EXPECT_EQ(frozen.statistics().coarse_points, kept.size());
    EXPECT_EQ(frozen.statistics().coarse_voxels, reference.size());
    EXPECT_GE(frozen.statistics().coarse_pool_bytes,
              kept.size() * sizeof(Point));
    EXPECT_GT(frozen.statistics().coarse_table_bytes, 0U);

    // The fine map is what it was without a coarse spec.
    const auto plain = startup
                           ? LocalizationMap::forStartup(clouds, kParameters)
                           : LocalizationMap::forSwitch(clouds, kParameters);
    EXPECT_EQ(frozen.statistics().points_kept, plain.statistics().points_kept);
    EXPECT_EQ(frozen.statistics().voxels, plain.statistics().voxels);
    EXPECT_TRUE(sameBytes(dynamic_cast<const VoxelHashMap &>(frozen.map())
                              .getPointCloudRepresentation(),
                          dynamic_cast<const VoxelHashMap &>(plain.map())
                              .getPointCloudRepresentation()));
  }
}

TEST(LocalizationMapCoarse, KeepsTheFirstPointsOfAVoxelInInputOrder) {
  // Four points in one coarse voxel (1 m), in two fine voxels (0.5 m), across
  // two clouds: the coarse map keeps the first two, in input order, whatever
  // the fine map does with them.
  auto first = std::make_shared<PointCloud>();
  first->emplace_back(0.1F, 0.1F, 0.1F, 1.0F);
  first->emplace_back(0.7F, 0.1F, 0.1F, 2.0F);
  auto second = std::make_shared<PointCloud>();
  second->emplace_back(0.2F, 0.2F, 0.2F, 3.0F);
  second->emplace_back(0.8F, 0.2F, 0.2F, 4.0F);
  const auto frozen = LocalizationMap::forSwitch(
      {first, second},
      LocalizationMapParameters{0.5F, 8, 1, CoarseMapParameters{1.0F, 2, 1}});
  const PointCloud &coarse = frozen.coarseMap().getPointCloudRepresentation();
  ASSERT_EQ(coarse.size(), 2U);
  EXPECT_EQ(coarse[0].intensity, 1.0F);
  EXPECT_EQ(coarse[1].intensity, 2.0F);
  EXPECT_EQ(frozen.statistics().points_kept, 4U);
  EXPECT_EQ(frozen.statistics().coarse_points, 2U);
  EXPECT_EQ(frozen.statistics().coarse_voxels, 1U);
}

TEST(LocalizationMapCoarse, BothMapsAreFilledBeforeAnInputCloudIsReleased) {
  std::vector<SharedCloud> clouds = {randomCloud(1000, 5.0F, 1),
                                     randomCloud(1000, 5.0F, 2)};
  const std::vector<SharedCloud> mine = clouds;
  const auto frozen =
      LocalizationMap::forStartup(std::move(clouds), withCoarse(1.0F, 3, 1));
  EXPECT_EQ(mine[0].use_count(), 1);
  EXPECT_EQ(mine[1].use_count(), 1);
  // Both clouds are in the coarse map: its points come from both.
  VoxelHashMap reference(1.0F, 3);
  reference.addScan(*mine[0]);
  reference.addScan(*mine[1]);
  EXPECT_EQ(frozen.statistics().coarse_points,
            reference.getPointCloudRepresentation().size());
}

TEST(LocalizationMapCoarse, IsFrozenAndKeepsItsVersion) {
  const auto frozen = LocalizationMap::forSwitch({randomCloud(2000, 4.0F, 8)},
                                                 withCoarse(1.0F, 4, 2));
  const VoxelHashMap &coarse = frozen.coarseMap();
  const auto version = coarse.contentVersion();
  EXPECT_THROW(
      const_cast<VoxelHashMap &>(coarse).addScan(PointCloud{Point(9, 9, 9)}),
      std::logic_error);
  EXPECT_THROW(const_cast<VoxelHashMap &>(coarse).clear(), std::logic_error);
  EXPECT_EQ(coarse.contentVersion(), version);
  // Not the same map as the fine one, and a different version.
  EXPECT_NE(&coarse, dynamic_cast<const VoxelHashMap *>(&frozen.map()));
  EXPECT_NE(coarse.contentVersion(), frozen.map().contentVersion());
}

TEST(LocalizationMapCoarse, ReleaseForMappingDropsIt) {
  auto frozen = LocalizationMap::forStartup({randomCloud(2000, 4.0F, 9)},
                                            withCoarse(1.0F, 4, 2));
  ASSERT_TRUE(frozen.hasCoarseMap());
  ASSERT_GT(frozen.statistics().coarse_voxels, 0U);
  const auto map = frozen.releaseForMapping();
  EXPECT_FALSE(frozen.hasCoarseMap());
  EXPECT_THROW(frozen.coarseMap(), std::logic_error);
  EXPECT_EQ(frozen.statistics().coarse_points, 0U);
  EXPECT_EQ(frozen.statistics().coarse_voxels, 0U);
  EXPECT_EQ(frozen.statistics().coarse_pool_bytes, 0U);
  EXPECT_EQ(frozen.statistics().coarse_table_bytes, 0U);
  EXPECT_FALSE(map->isFrozen());
}

TEST(LocalizationMapCoarse, WithoutASpecNothingChanges) {
  const auto frozen =
      LocalizationMap::forStartup({randomCloud(2000, 4.0F, 4)}, kParameters);
  EXPECT_FALSE(frozen.hasCoarseMap());
  EXPECT_THROW(frozen.coarseMap(), std::logic_error);
  EXPECT_EQ(frozen.statistics().coarse_points, 0U);
  EXPECT_EQ(frozen.statistics().coarse_voxels, 0U);
  EXPECT_EQ(frozen.statistics().coarse_pool_bytes, 0U);
  EXPECT_EQ(frozen.statistics().coarse_table_bytes, 0U);
  EXPECT_FALSE(kParameters.coarse.has_value());
}

TEST(LocalizationMapCoarse, BadCoarseParametersAreRefused) {
  const std::vector<SharedCloud> clouds = {randomCloud(100, 2.0F, 1)};
  EXPECT_THROW(LocalizationMap::forStartup(clouds, withCoarse(0.0F, 4, 1)),
               std::invalid_argument);
  EXPECT_THROW(
      LocalizationMap::forStartup(clouds, withCoarse(std::nanf(""), 4, 1)),
      std::invalid_argument);
  EXPECT_THROW(LocalizationMap::forStartup(clouds, withCoarse(1.0F, 0, 1)),
               std::invalid_argument);
  EXPECT_THROW(LocalizationMap::forStartup(clouds, withCoarse(1.0F, 4, -1)),
               std::invalid_argument);
  EXPECT_THROW(LocalizationMap::forStartup(clouds, withCoarse(1.0F, 4, 9)),
               std::invalid_argument);
  EXPECT_NO_THROW(LocalizationMap::forStartup(clouds, withCoarse(1.0F, 4, 8)));
}

TEST(LocalizationMapCoarse, MovesWithTheMap) {
  auto first = LocalizationMap::forSwitch({randomCloud(500, 2.0F, 4)},
                                          withCoarse(1.0F, 4, 2));
  const VoxelHashMap *coarse = &first.coarseMap();
  LocalizationMap second = std::move(first);
  EXPECT_TRUE(second.hasCoarseMap());
  EXPECT_EQ(&second.coarseMap(), coarse);
}

TEST(LocalizationMap, NormalsGivenAtStartUpArriveAtTheKeptPoints) {
  // Dense enough that some points are refused, over clouds with a null one
  // among them.
  const std::vector<SharedCloud> clouds = {randomCloud(4000, 4.0F, 1), nullptr,
                                           randomCloud(3000, 4.0F, 2)};
  std::vector<Eigen::Vector3f> normals;
  for (int i = 0; i < 7000; ++i) {
    normals.emplace_back(static_cast<float>(i), 1.0F, 0.0F);
  }

  const auto frozen = LocalizationMap::forStartup(clouds, kParameters, normals);
  ASSERT_LT(frozen.statistics().points_kept, normals.size());
  std::size_t checked = 0;
  for (const auto &chunk : frozen.chunks()) {
    for (const Point &point : *chunk) {
      // randomCloud() numbers its points in the intensity.
      const auto nearest = frozen.map().getClosestNeighbor(point);
      const auto first = static_cast<std::size_t>(point.intensity);
      const std::size_t row =
          nearest.normal.x() < 4000.0F ? first : first + 4000;
      EXPECT_EQ(nearest.normal, normals[row]);
      const Point &source =
          row < 4000 ? (*clouds[0])[row] : (*clouds[2])[row - 4000];
      EXPECT_EQ(source.x, point.x);
      ++checked;
    }
  }
  EXPECT_EQ(checked, frozen.statistics().points_kept);
}

TEST(LocalizationMap, ANormalCountThatDoesNotFitThePointsIsRefused) {
  const std::vector<SharedCloud> clouds = {randomCloud(10, 4.0F, 1)};
  for (const std::size_t count : {9U, 11U}) {
    EXPECT_THROW(
        LocalizationMap::forStartup(
            clouds, kParameters,
            std::vector<Eigen::Vector3f>(count, Eigen::Vector3f::UnitZ())),
        std::invalid_argument);
  }
}
