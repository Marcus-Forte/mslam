#include "mslam/map/VoxelHashMap.hh"
#include <algorithm>
#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace mslam;

class TestVoxelHashMap : public ::testing::Test {
public:
  void SetUp() override { map_ = std::make_unique<VoxelHashMap>(0.1, 5); }

protected:
  std::unique_ptr<VoxelHashMap> map_;
};

/// Up to @p count neighbors of @p query, nearest first, as
/// IMap::findClosestNeighbors() fills them.
static std::vector<IMap::Neighbor>
closestNeighbors(const IMap &map, const Point &query, int count) {
  std::vector<IMap::Neighbor> neighbors(
      count > 0 ? static_cast<std::size_t>(count) : 0);
  neighbors.resize(map.findClosestNeighbors(query, neighbors));
  return neighbors;
}

TEST_F(TestVoxelHashMap, test_max_points_per_bucket) {

  for (int i = 0; i < 10; ++i) {
    PointCloud scan;
    scan.emplace_back(0.5, 0.5, 0.5);
    map_->addScan(scan);
  }
  auto map_rep = map_->getPointCloudRepresentation();
  EXPECT_EQ(map_rep.size(), 5);

  EXPECT_EQ(map_rep[0].x, 0.5);
  EXPECT_EQ(map_rep[0].y, 0.5);
  EXPECT_EQ(map_rep[0].z, 0.5);

  EXPECT_EQ(map_rep[4].x, 0.5);
  EXPECT_EQ(map_rep[4].y, 0.5);
  EXPECT_EQ(map_rep[4].z, 0.5);
}

TEST_F(TestVoxelHashMap, query_point_inside_voxel_corners) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);
  PointCloud scan;
  scan.emplace_back(0.9, 0.9, 0.0);
  scan.emplace_back(0.1, 0.1, 0.0);
  scan.emplace_back(0.1, 0.9, 0.0);
  scan.emplace_back(0.9, 0.1, 0.0);

  map_->addScan(scan);

  auto neighbor = map_->getClosestNeighbor({0.8, 0.8, 0.0});
  // squared dist (0.8, 0.8) -> (0.9 ,0.9) = squaredNorm(0.1, 0.1)
  EXPECT_NEAR(neighbor.squared_distance,
              Eigen::Vector2d(0.1, 0.1).squaredNorm(), 1e-5);
  EXPECT_NEAR(neighbor.point.x, 0.9, 1e-5);
  EXPECT_NEAR(neighbor.point.y, 0.9, 1e-5);
  EXPECT_NEAR(neighbor.point.z, 0.0, 1e-5);

  neighbor = map_->getClosestNeighbor({0.3, 0.3, 0.0});
  // squared dist (0.3, 0.3) -> (0.1, 0.1) = squaredNorm(0.2, 0.2)
  EXPECT_NEAR(neighbor.squared_distance,
              Eigen::Vector2d(0.2, 0.2).squaredNorm(), 1e-5);
  EXPECT_NEAR(neighbor.point.x, 0.1, 1e-5);
  EXPECT_NEAR(neighbor.point.y, 0.1, 1e-5);

  neighbor = map_->getClosestNeighbor({0.15, 0.75, 0.0});
  // squared dist (0.15, 0.75) -> (0.1 0.9) = squaredNorm(0.05, 0.15)
  EXPECT_NEAR(neighbor.squared_distance,
              Eigen::Vector2d(0.05, 0.15).squaredNorm(), 1e-5);
  EXPECT_NEAR(neighbor.point.x, 0.1, 1e-5);
  EXPECT_NEAR(neighbor.point.y, 0.9, 1e-5);

  neighbor = map_->getClosestNeighbor({0.7, 0.2, 0.0});
  // squared dist (0.7, 0.2) -> (0.9, 0.1) = squaredNorm(0.2, 0.1)
  EXPECT_NEAR(neighbor.squared_distance,
              Eigen::Vector2d(0.2, 0.1).squaredNorm(), 1e-5);
  EXPECT_NEAR(neighbor.point.x, 0.9, 1e-5);
  EXPECT_NEAR(neighbor.point.y, 0.1, 1e-5);
}

TEST_F(TestVoxelHashMap, query_point_outside_voxel_corners) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);

  PointCloud scan;
  scan.emplace_back(0.9, 0.9, 0.0);
  scan.emplace_back(0.1, 0.1, 0.0);
  scan.emplace_back(0.1, 0.9, 0.0);
  scan.emplace_back(0.9, 0.1, 0.0);

  map_->addScan(scan);

  auto neighbor = map_->getClosestNeighbor({-0.5, -0.5, 0.0});
  // squared dist (-0.5, -0.5) -> (0.1 ,0.1) = squaredNorm(0.6, 0.6)
  EXPECT_NEAR(neighbor.squared_distance,
              Eigen::Vector2d(0.6, 0.6).squaredNorm(), 1e-5);
  EXPECT_NEAR(neighbor.point.x, 0.1, 1e-5);
  EXPECT_NEAR(neighbor.point.y, 0.1, 1e-5);

  neighbor = map_->getClosestNeighbor({-1.5, -1.5, 0.0});
  // Point outside voxel resolution, return convention is (0,0) and distance
  // is numeric max.
  EXPECT_EQ(neighbor.squared_distance, std::numeric_limits<float>::max());
  EXPECT_EQ(neighbor.point.x, 0.0);
  EXPECT_EQ(neighbor.point.y, 0.0);
}

TEST_F(TestVoxelHashMap, query_point_adjacent_voxels) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);

  PointCloud scan;
  scan.emplace_back(0.5, 0.5, 0.0);

  map_->setNumAdjacentVoxelSearch(1);
  map_->addScan(scan);

  auto neighbor = map_->getClosestNeighbor({1.5, 1.5, 0.0});
  // query inside default adjacent voxel.
  EXPECT_EQ(neighbor.point.x, 0.5);
  EXPECT_EQ(neighbor.point.y, 0.5);

  neighbor = map_->getClosestNeighbor({2.5, 2.5, 0.0});
  // query outside default adjacent voxel.
  EXPECT_EQ(neighbor.point.x, 0.0);
  EXPECT_EQ(neighbor.point.y, 0.0);
  // Increase adjacent search. Hereafter 0.5 will be found.
  map_->setNumAdjacentVoxelSearch(2);
  neighbor = map_->getClosestNeighbor({2.5, 2.5, 0.0});
  EXPECT_EQ(neighbor.point.x, 0.5);
  EXPECT_EQ(neighbor.point.y, 0.5);
}

TEST_F(TestVoxelHashMap, query_multiple_closest_neighbors) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);

  PointCloud scan;
  scan.emplace_back(0.1, 0.1, 0.0);
  scan.emplace_back(0.2, 0.2, 0.0);
  scan.emplace_back(0.8, 0.8, 0.0);
  scan.emplace_back(1.1, 1.1, 0.0);

  map_->setNumAdjacentVoxelSearch(1);
  map_->addScan(scan);

  const auto neighbors = closestNeighbors(*map_, {0.0, 0.0, 0.0}, 3);
  ASSERT_EQ(neighbors.size(), 3);

  EXPECT_NEAR(neighbors[0].first.x, 0.1, 1e-5);
  EXPECT_NEAR(neighbors[0].first.y, 0.1, 1e-5);
  EXPECT_NEAR(neighbors[1].first.x, 0.2, 1e-5);
  EXPECT_NEAR(neighbors[1].first.y, 0.2, 1e-5);
  EXPECT_NEAR(neighbors[2].first.x, 0.8, 1e-5);
  EXPECT_NEAR(neighbors[2].first.y, 0.8, 1e-5);

  EXPECT_LE(neighbors[0].second, neighbors[1].second);
  EXPECT_LE(neighbors[1].second, neighbors[2].second);
}

TEST_F(TestVoxelHashMap, query_multiple_neighbors_invalid_count) {
  const auto neighbors = closestNeighbors(*map_, {0.0, 0.0, 0.0}, 0);
  EXPECT_TRUE(neighbors.empty());
}

TEST_F(TestVoxelHashMap, prune_removes_voxels_beyond_range) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);
  PointCloud scan;
  scan.emplace_back(0.5, 0.5, 0.5);
  scan.emplace_back(10.5, 10.5, 10.5);
  map_->addScan(scan);

  map_->prune(Point{0.0F, 0.0F, 0.0F}, 2.0F, 0);
  EXPECT_EQ(map_->size(), 1U);

  const auto representation = map_->getPointCloudRepresentation();
  ASSERT_EQ(representation.size(), 1U);
  EXPECT_FLOAT_EQ(representation[0].x, 0.5F);
}

TEST_F(TestVoxelHashMap, prune_budget_keeps_voxels_nearest_to_center) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);
  for (int i = 0; i < 10; ++i) {
    PointCloud scan;
    scan.emplace_back(static_cast<float>(i) + 0.5F, 0.5F, 0.5F);
    map_->addScan(scan);
  }
  ASSERT_EQ(map_->size(), 10U);

  map_->prune(Point{0.5F, 0.5F, 0.5F}, 0.0F, 4);
  EXPECT_LE(map_->size(), 4U);

  // Only the voxels closest to the center survive.
  for (const auto &point : map_->getPointCloudRepresentation()) {
    EXPECT_LE(point.x, 4.5F);
  }
}

TEST_F(TestVoxelHashMap, prune_bounds_unbounded_insertion) {
  map_ = std::make_unique<VoxelHashMap>(0.1, 5);
  const Point center{0.0F, 0.0F, 0.0F};

  std::mt19937 rng(42);
  std::uniform_real_distribution<float> noise(-5.0F, 5.0F);

  for (int scan = 0; scan < 200; ++scan) {
    PointCloud cloud;
    cloud.reserve(500);
    for (int i = 0; i < 500; ++i) {
      cloud.emplace_back(noise(rng), noise(rng), noise(rng));
    }
    map_->addScan(cloud);
    map_->prune(center, 0.0F, 1000);
  }

  EXPECT_LE(map_->size(), 1000U);
}

TEST_F(TestVoxelHashMap, representation_is_rebuilt_after_prune) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 5);
  PointCloud scan;
  scan.emplace_back(0.5, 0.5, 0.5);
  scan.emplace_back(10.5, 10.5, 10.5);
  map_->addScan(scan);
  ASSERT_EQ(map_->getPointCloudRepresentation().size(), 2U);

  map_->prune(Point{0.0F, 0.0F, 0.0F}, 2.0F, 0);
  EXPECT_EQ(map_->getPointCloudRepresentation().size(), 1U);
}

TEST_F(TestVoxelHashMap, reuses_storage_after_pruning_voxels) {
  map_ = std::make_unique<VoxelHashMap>(1.0, 2);
  PointCloud scan;
  scan.emplace_back(0.5F, 0.5F, 0.5F);
  scan.emplace_back(10.5F, 10.5F, 10.5F);
  map_->addScan(scan);

  map_->prune(Point{0.5F, 0.5F, 0.5F}, 0.0F, 1);

  PointCloud next_scan;
  next_scan.emplace_back(20.5F, 20.5F, 20.5F);
  map_->addScan(next_scan);

  ASSERT_EQ(map_->getPointCloudRepresentation().size(), 2U);
  const auto neighbor = map_->getClosestNeighbor({20.5F, 20.5F, 20.5F});
  EXPECT_FLOAT_EQ(neighbor.point.x, 20.5F);
  EXPECT_FLOAT_EQ(neighbor.point.y, 20.5F);
  EXPECT_FLOAT_EQ(neighbor.point.z, 20.5F);
}

namespace {

// Reference implementation: scan every stored point whose voxel lies within
// `radius` voxels of the query voxel, in the same shift order as the map.
struct ReferenceSearch {
  const PointCloud &points;
  float inverse_voxel_size;
  int radius;

  bool inNeighbourhood(const Point &point, const Voxel3 &query_voxel) const {
    const Voxel3 voxel = PointToVoxel(point, inverse_voxel_size);
    return (voxel - query_voxel).cwiseAbs().maxCoeff() <= radius;
  }

  std::vector<IMap::Neighbor> sortedCandidates(const Point &query) const {
    const Voxel3 query_voxel = PointToVoxel(query, inverse_voxel_size);
    std::vector<IMap::Neighbor> candidates;
    for (const auto &point : points) {
      if (!inNeighbourhood(point, query_voxel)) {
        continue;
      }
      const float dx = point.x - query.x;
      const float dy = point.y - query.y;
      const float dz = point.z - query.z;
      candidates.emplace_back(Point{point.x, point.y, point.z},
                              dx * dx + dy * dy + dz * dz);
    }
    std::stable_sort(
        candidates.begin(), candidates.end(),
        [](const auto &a, const auto &b) { return a.second < b.second; });
    return candidates;
  }
};

PointCloud randomCloud(std::mt19937 &rng, int count, float extent,
                       bool snap_to_grid) {
  std::uniform_real_distribution<float> coordinate(-extent, extent);
  PointCloud cloud;
  for (int i = 0; i < count; ++i) {
    Point point(coordinate(rng), coordinate(rng), coordinate(rng));
    if (snap_to_grid) {
      point.x = std::round(point.x * 20.0F) / 20.0F;
      point.y = std::round(point.y * 20.0F) / 20.0F;
      point.z = std::round(point.z * 20.0F) / 20.0F;
    }
    cloud.push_back(point);
  }
  return cloud;
}

} // namespace

TEST(VoxelHashMapSearch, ClosestNeighborMatchesExhaustiveSearch) {
  std::mt19937 rng(1234);
  for (const int radius : {1, 2}) {
    for (const bool snapped : {false, true}) {
      VoxelHashMap map(0.1F, 5);
      map.setNumAdjacentVoxelSearch(radius);
      // Several scans, so buckets fill up and overflowing points are dropped.
      for (int scan = 0; scan < 4; ++scan) {
        map.addScan(randomCloud(rng, 4000, 1.0F, snapped));
      }
      const PointCloud stored = map.getPointCloudRepresentation();
      const ReferenceSearch reference{stored, 10.0F, radius};

      for (const auto &query : randomCloud(rng, 3000, 1.3F, false)) {
        const auto candidates = reference.sortedCandidates(query);
        const auto result = map.getClosestNeighbor(query);
        if (candidates.empty()) {
          EXPECT_EQ(result.squared_distance, std::numeric_limits<float>::max());
          continue;
        }
        // Distances must be identical. Only an exact tie may pick a different
        // point, and the lowest-shift rule is checked below by value.
        ASSERT_EQ(result.squared_distance, candidates.front().second);
      }
    }
  }
}

TEST(VoxelHashMapSearch, ClosestNNeighborsMatchExhaustiveSearch) {
  std::mt19937 rng(99);
  for (const bool snapped : {false, true}) {
    VoxelHashMap map(0.1F, 5);
    for (int scan = 0; scan < 4; ++scan) {
      map.addScan(randomCloud(rng, 4000, 1.0F, snapped));
    }
    const PointCloud stored = map.getPointCloudRepresentation();
    const ReferenceSearch reference{stored, 10.0F, 1};

    for (const int count : {1, 3, 5, 12}) {
      for (const auto &query : randomCloud(rng, 1500, 1.3F, false)) {
        const auto candidates = reference.sortedCandidates(query);
        const auto result = closestNeighbors(map, query, count);
        const auto expected_size =
            std::min<size_t>(candidates.size(), static_cast<size_t>(count));
        ASSERT_EQ(result.size(), expected_size);
        for (size_t i = 0; i < expected_size; ++i) {
          // The k-th distance is unique even when equidistant points could be
          // returned in either order.
          ASSERT_EQ(result[i].second, candidates[i].second) << "rank " << i;
        }
      }
    }
  }
}

TEST(VoxelHashMapSearch, FindClosestNeighborsFillsCallerBuffer) {
  VoxelHashMap map(1.0F, 5);
  PointCloud scan;
  scan.emplace_back(0.1F, 0.1F, 0.0F);
  scan.emplace_back(0.2F, 0.2F, 0.0F);
  scan.emplace_back(0.8F, 0.8F, 0.0F);
  map.addScan(scan);

  std::array<IMap::Neighbor, 8> buffer;
  const auto count =
      map.findClosestNeighbors({0.0F, 0.0F, 0.0F}, std::span(buffer.data(), 2));
  ASSERT_EQ(count, 2U);
  EXPECT_FLOAT_EQ(buffer[0].first.x, 0.1F);
  EXPECT_FLOAT_EQ(buffer[1].first.x, 0.2F);
  // Entries past the requested size are untouched.
  EXPECT_EQ(buffer[2].second, 0.0F);

  EXPECT_EQ(
      map.findClosestNeighbors({0.0F, 0.0F, 0.0F}, std::span<IMap::Neighbor>{}),
      0U);
  // 5 neighbors requested, only 3 exist.
  EXPECT_EQ(
      map.findClosestNeighbors({0.0F, 0.0F, 0.0F}, std::span(buffer.data(), 5)),
      3U);
}

TEST(VoxelHashMapSearch, LargeCoordinatesAreNotSkippedByVoxelBounds) {
  // Far from the origin float rounding of voxel boundaries is coarse; the
  // voxel lower bound must stay conservative.
  std::mt19937 rng(5);
  VoxelHashMap map(0.1F, 5);
  std::uniform_real_distribution<float> offset(-0.5F, 0.5F);
  PointCloud cloud;
  for (int i = 0; i < 5000; ++i) {
    cloud.emplace_back(900.0F + offset(rng), -700.0F + offset(rng),
                       300.0F + offset(rng));
  }
  map.addScan(cloud);
  const PointCloud stored = map.getPointCloudRepresentation();
  const ReferenceSearch reference{stored, 10.0F, 1};
  for (int i = 0; i < 3000; ++i) {
    const Point query(900.0F + offset(rng), -700.0F + offset(rng),
                      300.0F + offset(rng));
    const auto candidates = reference.sortedCandidates(query);
    const auto result = map.getClosestNeighbor(query);
    if (!candidates.empty()) {
      ASSERT_EQ(result.squared_distance, candidates.front().second);
    }
  }
}

TEST(VoxelHashMapSearch, SearchRadiusIsValidated) {
  VoxelHashMap map(0.1F, 5);
  EXPECT_THROW(map.setNumAdjacentVoxelSearch(-1), std::invalid_argument);
  EXPECT_THROW(
      map.setNumAdjacentVoxelSearch(VoxelHashMap::kMaxAdjacentVoxels + 1),
      std::invalid_argument);
  EXPECT_NO_THROW(
      map.setNumAdjacentVoxelSearch(VoxelHashMap::kMaxAdjacentVoxels));
}

TEST(VoxelHashMapSearch, VoxelHashSpreadsLowBits) {
  // robin_map masks the low bits: a lattice of voxels must not collapse onto
  // few buckets.
  std::hash<Voxel3> hash;
  std::set<std::size_t> buckets;
  for (int x = 0; x < 32; ++x)
    for (int y = 0; y < 32; ++y)
      for (int z = 0; z < 8; ++z)
        buckets.insert(hash(Voxel3(x, y, z)) & 0x3FFF);
  // 8192 keys into 16384 buckets: a random hash occupies ~6.4k of them.
  EXPECT_GT(buckets.size(), 5500U);
}

TEST(VoxelHashMapSearch, ClosestNeighborTieResolvesToLowestShift) {
  // Equidistant points in the home voxel and in the dx = -1 voxel. An
  // exhaustive scan in shift order returns the dx = -1 point even though the
  // home voxel is visited first.
  VoxelHashMap map(1.0F, 5);
  PointCloud scan;
  scan.emplace_back(0.75F, 0.5F, 0.5F);  // home voxel (0,0,0)
  scan.emplace_back(-0.25F, 0.5F, 0.5F); // voxel (-1,0,0)
  map.addScan(scan);

  const auto neighbor = map.getClosestNeighbor({0.25F, 0.5F, 0.5F});
  EXPECT_FLOAT_EQ(neighbor.squared_distance, 0.25F);
  EXPECT_FLOAT_EQ(neighbor.point.x, -0.25F);
}

// --- freeze() and the content version ---

namespace {

PointCloud pointsAt(std::initializer_list<float> xs) {
  PointCloud cloud;
  for (const float x : xs) {
    cloud.emplace_back(x, 0.5F, 0.5F);
  }
  return cloud;
}

} // namespace

TEST(VoxelHashMapFreeze, EveryWriterThrowsWhileFrozenAndNamesItsMethod) {
  VoxelHashMap map(1.0F, 3);
  map.addScan(pointsAt({0.5F, 1.5F}));
  map.freeze();
  ASSERT_TRUE(map.isFrozen());

  const auto message_of = [](auto &&call) {
    try {
      call();
    } catch (const std::logic_error &error) {
      return std::string(error.what());
    }
    return std::string("no exception");
  };
  EXPECT_NE(message_of([&] { map.addScan(pointsAt({9.5F})); }).find("addScan"),
            std::string::npos);
  EXPECT_NE(message_of([&] { map.prune({0, 0, 0}, 1.0F, 1); }).find("prune"),
            std::string::npos);
  EXPECT_NE(message_of([&] { map.clear(); }).find("clear"), std::string::npos);
  EXPECT_NE(message_of([&] {
              map.setNumAdjacentVoxelSearch(2);
            }).find("setNumAdjacentVoxelSearch"),
            std::string::npos);
  // A no-op call throws too: "frozen" is a property of the map, not of the
  // call's effect.
  EXPECT_THROW(map.addScan({}), std::logic_error);
  EXPECT_THROW(map.prune({0, 0, 0}, 0.0F, 0), std::logic_error);
  EXPECT_THROW(map.setNumAdjacentVoxelSearch(map.numAdjacentVoxelSearch()),
               std::logic_error);

  // Nothing changed.
  EXPECT_EQ(map.size(), 2U);
  EXPECT_EQ(map.numAdjacentVoxelSearch(), 1);
}

TEST(VoxelHashMapFreeze, ReadsKeepWorkingWhileFrozen) {
  VoxelHashMap map(1.0F, 3);
  map.addScan(pointsAt({0.25F, 1.25F, 5.25F}));
  map.freeze();

  const auto neighbor = map.getClosestNeighbor({0.3F, 0.5F, 0.5F});
  EXPECT_FLOAT_EQ(neighbor.point.x, 0.25F);
  std::array<IMap::Neighbor, 2> out{};
  EXPECT_EQ(map.findClosestNeighbors({0.3F, 0.5F, 0.5F}, out), 2U);
  EXPECT_EQ(map.getPointCloudRepresentation().size(), 3U);
  EXPECT_EQ(closestNeighbors(map, {0.3F, 0.5F, 0.5F}, 5).size(), 2U);
  EXPECT_EQ(map.size(), 3U);
}

TEST(VoxelHashMapFreeze, UnfreezeRestoresWrites) {
  VoxelHashMap map(1.0F, 3);
  map.freeze();
  EXPECT_THROW(map.addScan(pointsAt({0.5F})), std::logic_error);
  map.unfreeze();
  EXPECT_FALSE(map.isFrozen());
  EXPECT_EQ(map.addScan(pointsAt({0.5F})).size(), 1U);
  map.setNumAdjacentVoxelSearch(2);
  map.prune({0, 0, 0}, 0.0F, 0);
  map.clear();
  EXPECT_EQ(map.size(), 0U);
  // Freezing twice and unfreezing twice are harmless.
  map.freeze();
  map.freeze();
  map.unfreeze();
  map.unfreeze();
  EXPECT_FALSE(map.isFrozen());
}

TEST(VoxelHashMapFreeze, ConcurrentReadersAgreeWithASequentialRun) {
  VoxelHashMap map(0.5F, 4);
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> coordinate(-5.0F, 5.0F);
  PointCloud scan;
  for (int i = 0; i < 4000; ++i) {
    scan.emplace_back(coordinate(rng), coordinate(rng), coordinate(rng));
  }
  map.addScan(scan);
  map.freeze();

  std::vector<Point> queries;
  for (int i = 0; i < 500; ++i) {
    queries.emplace_back(coordinate(rng), coordinate(rng), coordinate(rng));
  }
  std::vector<float> expected;
  for (const auto &query : queries) {
    expected.push_back(map.getClosestNeighbor(query).squared_distance);
  }
  std::vector<std::vector<float>> got(4);
  std::vector<std::thread> threads;
  for (auto &result : got) {
    threads.emplace_back([&] {
      for (const auto &query : queries) {
        result.push_back(map.getClosestNeighbor(query).squared_distance);
      }
    });
  }
  for (auto &thread : threads) {
    thread.join();
  }
  for (const auto &result : got) {
    EXPECT_EQ(result, expected);
  }
}

TEST(VoxelHashMapVersion, EveryMapHasOneAndTwoMapsDiffer) {
  VoxelHashMap first(1.0F, 2);
  VoxelHashMap second(1.0F, 2);
  ASSERT_TRUE(first.contentVersion().has_value());
  ASSERT_TRUE(second.contentVersion().has_value());
  EXPECT_NE(*first.contentVersion(), *second.contentVersion());
  // The same content in two maps is still two versions.
  first.addScan(pointsAt({0.5F}));
  second.addScan(pointsAt({0.5F}));
  EXPECT_NE(*first.contentVersion(), *second.contentVersion());
  // Through the interface.
  const IMap &as_interface = first;
  EXPECT_EQ(as_interface.contentVersion(), first.contentVersion());
}

TEST(VoxelHashMapVersion, ChangesExactlyWhenTheContentOrTheRadiusChanges) {
  VoxelHashMap map(1.0F, 1);
  auto version = *map.contentVersion();
  const auto changed = [&] {
    const auto now = *map.contentVersion();
    const bool differs = now != version;
    version = now;
    return differs;
  };

  // An addScan that inserted a point.
  EXPECT_EQ(map.addScan(pointsAt({0.5F})).size(), 1U);
  EXPECT_TRUE(changed());
  // One that inserted nothing: the voxel is full (1 point per voxel), and an
  // empty scan.
  EXPECT_EQ(map.addScan(pointsAt({0.6F})).size(), 0U);
  EXPECT_FALSE(changed());
  map.addScan({});
  EXPECT_FALSE(changed());

  // The point-copy rebuild.
  (void)map.getPointCloudRepresentation();
  map.addScan(pointsAt({2.5F}));
  EXPECT_TRUE(changed());
  (void)map.getPointCloudRepresentation(); // rebuilds: the copy was dirty
  EXPECT_FALSE(changed());

  // Reads, freeze, unfreeze.
  (void)map.getClosestNeighbor({0.5F, 0.5F, 0.5F});
  map.freeze();
  EXPECT_FALSE(changed());
  map.unfreeze();
  EXPECT_FALSE(changed());

  // A search radius change, and the same value again.
  map.setNumAdjacentVoxelSearch(2);
  EXPECT_TRUE(changed());
  map.setNumAdjacentVoxelSearch(2);
  EXPECT_FALSE(changed());

  // A prune that erases nothing, and one that erases a voxel.
  map.prune({0.0F, 0.0F, 0.0F}, 100.0F, 0);
  EXPECT_FALSE(changed());
  map.prune({0.0F, 0.0F, 0.0F}, 0.0F, 0);
  EXPECT_FALSE(changed());
  map.prune({0.0F, 0.0F, 0.0F}, 1.5F, 0); // voxel (2,0,0) is farther
  EXPECT_EQ(map.size(), 1U);
  EXPECT_TRUE(changed());

  // A clear of a non-empty map, then of an empty one.
  map.clear();
  EXPECT_TRUE(changed());
  map.clear();
  EXPECT_FALSE(changed());
}

TEST(VoxelHashMapVersion, AFullyPrunedThenClearedMapKeepsItsVersion) {
  VoxelHashMap map(1.0F, 1);
  map.addScan(pointsAt({0.5F}));
  map.prune({100.0F, 0.0F, 0.0F}, 1.0F, 0);
  ASSERT_EQ(map.size(), 0U);
  const auto version = *map.contentVersion();
  map.clear(); // already empty: nothing changed
  EXPECT_EQ(*map.contentVersion(), version);
}

TEST(VoxelHashMapMemory, StatisticsGrowWithTheContent) {
  VoxelHashMap map(1.0F, 4);
  const auto empty = map.memoryStatistics();
  EXPECT_EQ(empty.voxels, 0U);
  EXPECT_EQ(empty.pool_bytes, 0U);
  PointCloud scan;
  for (int i = 0; i < 100; ++i) {
    scan.emplace_back(static_cast<float>(i) + 0.5F, 0.5F, 0.5F);
  }
  map.addScan(scan);
  const auto full = map.memoryStatistics();
  EXPECT_EQ(full.voxels, 100U);
  // 4 slots of 16 bytes per voxel, at least.
  EXPECT_GE(full.pool_bytes, 100U * 4U * sizeof(Point));
  EXPECT_GT(full.table_bytes, 100U * sizeof(Voxel3));
}

TEST(VoxelHashMapOccupancy, TellsWhetherTheVoxelOfAPointHoldsAnyPoint) {
  VoxelHashMap map(0.5F, 2);
  PointCloud scan;
  scan.emplace_back(0.6F, 0.6F, 0.6F); // voxel (1, 1, 1): [0.5, 1) per axis
  scan.emplace_back(-0.1F, 2.3F, 0.0F);
  map.addScan(scan);

  // Any point of an occupied voxel, not only the stored ones.
  EXPECT_TRUE(map.isOccupied({0.6F, 0.6F, 0.6F}));
  EXPECT_TRUE(map.isOccupied({0.99F, 0.5F, 0.75F}));
  EXPECT_TRUE(map.isOccupied({-0.4F, 2.1F, 0.4F}));
  // The neighbouring voxels, and the far ones, are empty (no search).
  EXPECT_FALSE(map.isOccupied({1.01F, 0.6F, 0.6F}));
  EXPECT_FALSE(map.isOccupied({0.49F, 0.6F, 0.6F}));
  EXPECT_FALSE(map.isOccupied({0.6F, 0.6F, -0.01F}));
  EXPECT_FALSE(map.isOccupied({10.0F, 10.0F, 10.0F}));
  EXPECT_FALSE(VoxelHashMap(0.5F, 2).isOccupied({0.6F, 0.6F, 0.6F}));
}

TEST(VoxelHashMapOccupancy, ChangesNothingAndWorksOnAFrozenVoxelMap) {
  VoxelHashMap map(0.25F, 1);
  PointCloud scan;
  scan.emplace_back(1.0F, 1.0F, 1.0F);
  map.addScan(scan);
  const auto version = map.contentVersion();
  const auto size = map.size();
  map.freeze();
  EXPECT_TRUE(map.isOccupied({1.1F, 1.1F, 1.1F}));
  EXPECT_FALSE(map.isOccupied({2.0F, 2.0F, 2.0F}));
  EXPECT_EQ(map.contentVersion(), version);
  EXPECT_EQ(map.size(), size);
}

TEST(VoxelHashMapOccupancy, AgreesWithThePointsOfTheMapAfterPruning) {
  VoxelHashMap map(0.5F, 1);
  PointCloud scan;
  scan.emplace_back(0.1F, 0.1F, 0.1F);
  scan.emplace_back(9.1F, 0.1F, 0.1F);
  map.addScan(scan);
  map.prune({0.0F, 0.0F, 0.0F}, 1.0F, 0);
  EXPECT_TRUE(map.isOccupied({0.2F, 0.2F, 0.2F}));
  EXPECT_FALSE(map.isOccupied({9.2F, 0.2F, 0.2F}));
}

TEST(SearchRadiusForGate, IsTheCeilingWithATolerance) {
  EXPECT_EQ(searchRadiusForGate(0.3, 0.1).voxels, 3); // 3.0000000000000004
  EXPECT_EQ(searchRadiusForGate(1.0, 0.25).voxels, 4);
  EXPECT_EQ(searchRadiusForGate(0.3, 0.25).voxels, 2);
  EXPECT_FALSE(searchRadiusForGate(1.0, 0.25).clamped);
  // At least one voxel, at most the map's limit.
  EXPECT_EQ(searchRadiusForGate(0.01, 0.25).voxels, 1);
  EXPECT_FALSE(searchRadiusForGate(0.01, 0.25).clamped);
  const SearchRadius clamped = searchRadiusForGate(1.0, 0.1);
  EXPECT_EQ(clamped.voxels, VoxelHashMap::kMaxAdjacentVoxels);
  EXPECT_TRUE(clamped.clamped);
  EXPECT_EQ(clamped.wanted, 10.0);
}

// --- The normals kept with the points ---

namespace {

// A distinct "normal" per number, to tell whose it is.
Eigen::Vector3f marker(int number) {
  return {static_cast<float>(number), 1.0F, -1.0F};
}

Eigen::Vector3f normalAt(const VoxelHashMap &map, const Point &point) {
  return map.getClosestNeighbor(point).normal;
}

void storeAt(const VoxelHashMap &map, const Point &point,
             const Eigen::Vector3f &normal) {
  map.storeNormal(map.getClosestNeighbor(point).id, normal);
}

} // namespace

TEST(VoxelHashMapNormals, AStoredNormalComesBackWithItsPointAndOnlyWithIt) {
  VoxelHashMap map(0.1F, 5);
  const Point first{0.02F, 0.02F, 0.02F};
  const Point neighbour{0.08F, 0.08F, 0.08F}; // the same voxel
  const Point far{5.05F, 0.05F, 0.05F};
  map.addScan({first, neighbour, far});
  EXPECT_TRUE(normalAt(map, first).isZero(0.0F));

  storeAt(map, first, marker(1));
  storeAt(map, far, marker(2));
  EXPECT_EQ(normalAt(map, first), marker(1));
  EXPECT_EQ(normalAt(map, far), marker(2));
  EXPECT_TRUE(normalAt(map, neighbour).isZero(0.0F));

  // Thousands of later points: the pool has grown and moved.
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> along(10.0F, 30.0F);
  PointCloud many;
  for (int i = 0; i < 20000; ++i) {
    many.emplace_back(along(rng), along(rng), along(rng));
  }
  map.addScan(many);
  EXPECT_EQ(normalAt(map, first), marker(1));
  EXPECT_EQ(normalAt(map, far), marker(2));

  // Other voxels are pruned.
  map.prune(Point{0.0F, 0.0F, 0.0F}, 8.0F, 0);
  EXPECT_EQ(normalAt(map, first), marker(1));
  EXPECT_EQ(normalAt(map, far), marker(2));
}

TEST(VoxelHashMapNormals, StoringChangesNoSearchNorTheVersionAlsoWhileFrozen) {
  VoxelHashMap map(0.1F, 5);
  const Point point{0.05F, 0.05F, 0.05F};
  map.addScan({point, Point{0.15F, 0.05F, 0.05F}});
  map.freeze();
  const auto version = map.contentVersion();
  const Point query{0.06F, 0.05F, 0.05F};
  const auto before = map.getClosestNeighbor(query);
  std::array<IMap::Neighbor, 5> neighbours_before{};
  const auto count = map.findClosestNeighbors(query, neighbours_before);

  storeAt(map, point, marker(7));

  EXPECT_EQ(map.contentVersion(), version);
  const auto after = map.getClosestNeighbor(query);
  EXPECT_EQ(after.id, before.id);
  EXPECT_EQ(after.point.x, before.point.x);
  EXPECT_EQ(after.squared_distance, before.squared_distance);
  EXPECT_EQ(after.normal, marker(7));
  std::array<IMap::Neighbor, 5> neighbours_after{};
  ASSERT_EQ(map.findClosestNeighbors(query, neighbours_after), count);
  for (std::size_t i = 0; i < count; ++i) {
    EXPECT_EQ(neighbours_after[i].first.x, neighbours_before[i].first.x);
    EXPECT_EQ(neighbours_after[i].second, neighbours_before[i].second);
  }
}

TEST(VoxelHashMapNormals, ARecycledChunkAndAClearedMapHaveNoOldNormal) {
  VoxelHashMap map(0.1F, 5);
  const Point pruned{5.05F, 0.05F, 0.05F};
  map.addScan({pruned});
  storeAt(map, pruned, marker(1));
  const auto old_id = map.getClosestNeighbor(pruned).id;
  map.prune(Point{0.0F, 0.0F, 0.0F}, 1.0F, 0);

  const Point recycled{0.05F, 0.05F, 0.05F};
  map.addScan({recycled});
  ASSERT_EQ(map.getClosestNeighbor(recycled).id, old_id);
  EXPECT_TRUE(normalAt(map, recycled).isZero(0.0F));

  storeAt(map, recycled, marker(2));
  map.clear();
  map.addScan({recycled});
  EXPECT_TRUE(normalAt(map, recycled).isZero(0.0F));
}

TEST(VoxelHashMapNormals, PointsAddedWithNormalsKeepThem) {
  VoxelHashMap map(0.1F, 2);
  const PointCloud scan = {Point{0.02F, 0.05F, 0.05F},
                           Point{0.05F, 0.05F, 0.05F},
                           Point{0.08F, 0.05F, 0.05F}, // no room for it
                           Point{1.05F, 0.05F, 0.05F}};
  const std::vector<Eigen::Vector3f> normals = {marker(1), marker(2), marker(3),
                                                marker(4)};
  EXPECT_EQ(map.addScan(scan, normals).size(), 3U);
  EXPECT_EQ(normalAt(map, scan[0]), marker(1));
  EXPECT_EQ(normalAt(map, scan[1]), marker(2));
  EXPECT_EQ(normalAt(map, scan[3]), marker(4));

  const auto version = map.contentVersion();
  const std::vector<Eigen::Vector3f> three(3, marker(9));
  const PointCloud more = {Point{3.0F, 0.0F, 0.0F}, Point{4.0F, 0.0F, 0.0F}};
  EXPECT_THROW(map.addScan(more, three), std::invalid_argument);
  EXPECT_EQ(map.contentVersion(), version);
  EXPECT_EQ(map.getPointCloudRepresentation().size(), 3U);
}
