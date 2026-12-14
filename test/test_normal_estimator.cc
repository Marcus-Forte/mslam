#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/NormalEstimator.hh"
#include "mslam/utils/Parallel.hh"

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <span>
#include <vector>

namespace {

using mslam::IMap;
using mslam::NormalEstimator;
using mslam::Point;
using mslam::PointCloud;
using mslam::VoxelHashMap;

// Reference normal: smallest-eigenvalue eigenvector from the iterative solver.
Eigen::Vector3d iterativeNormal(const std::vector<IMap::Neighbor> &neighbors) {
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto &[point, _] : neighbors) {
    centroid += Eigen::Vector3d(point.x, point.y, point.z);
  }
  centroid /= static_cast<double>(neighbors.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto &[point, _] : neighbors) {
    const Eigen::Vector3d centered =
        Eigen::Vector3d(point.x, point.y, point.z) - centroid;
    covariance += centered * centered.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  return solver.eigenvectors().col(0);
}

std::vector<IMap::Neighbor> planarNeighbors(std::mt19937 &rng, double noise,
                                            double spread, double offset) {
  std::normal_distribution<double> gaussian(0.0, 1.0);
  Eigen::Vector3d normal(gaussian(rng), gaussian(rng), gaussian(rng));
  normal.normalize();
  const Eigen::Vector3d u = normal.unitOrthogonal();
  const Eigen::Vector3d v = normal.cross(u);
  const Eigen::Vector3d origin =
      offset * Eigen::Vector3d(gaussian(rng), gaussian(rng), gaussian(rng));

  std::vector<IMap::Neighbor> neighbors;
  for (int i = 0; i < 5; ++i) {
    const Eigen::Vector3d p = origin + spread * gaussian(rng) * u +
                              spread * gaussian(rng) * v +
                              noise * gaussian(rng) * normal;
    neighbors.emplace_back(Point{static_cast<float>(p.x()),
                                 static_cast<float>(p.y()),
                                 static_cast<float>(p.z())},
                           0.0F);
  }
  return neighbors;
}

TEST(NormalEstimator, ClosedFormSolverMatchesIterativeSolverOnPlanarPatches) {
  std::mt19937 rng(17);
  for (const double noise : {0.0, 1e-3, 1e-2}) {
    for (const double offset : {0.0, 5.0, 50.0}) {
      for (int trial = 0; trial < 500; ++trial) {
        const auto neighbors = planarNeighbors(rng, noise, 0.1, offset);
        const auto normal = NormalEstimator::fromNeighbors(neighbors);
        ASSERT_TRUE(normal.has_value());
        EXPECT_NEAR(normal->norm(), 1.0, 1e-9);
        // Normals are defined up to sign.
        const double alignment =
            std::abs(normal->dot(iterativeNormal(neighbors)));
        EXPECT_GT(alignment, 1.0 - 1e-6)
            << "noise " << noise << " offset " << offset;
      }
    }
  }
}

TEST(NormalEstimator, TooFewNeighborsGiveNoNormal) {
  std::vector<IMap::Neighbor> two{{Point{0, 0, 0}, 0.0F},
                                  {Point{1, 0, 0}, 1.0F}};
  EXPECT_FALSE(NormalEstimator::fromNeighbors(two).has_value());
}

PointCloud flatGrid(float z) {
  PointCloud cloud;
  for (int x = 0; x < 5; ++x) {
    for (int y = 0; y < 5; ++y) {
      cloud.emplace_back(0.05F + 0.1F * static_cast<float>(x),
                         0.05F + 0.1F * static_cast<float>(y), z);
    }
  }
  return cloud;
}

TEST(NormalEstimator, EstimatesPlaneNormalFromMap) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));

  NormalEstimator estimator;
  estimator.reset(map);
  const auto normal = estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  ASSERT_TRUE(normal.has_value());
  EXPECT_NEAR(std::abs(normal->z()), 1.0, 1e-6);
}

TEST(NormalEstimator, CachesPerPointAndResetDropsTheCache) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));

  NormalEstimator estimator;
  estimator.reset(map);
  const Point query{0.25F, 0.25F, 0.25F};
  const auto first = estimator.estimate(query);
  EXPECT_EQ(estimator.cachedCount(), 1U);
  const auto second = estimator.estimate(query);
  EXPECT_EQ(estimator.cachedCount(), 1U);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, *second);

  // reset() always drops the cache, whatever the map's version says.
  VoxelHashMap tilted(0.1F, 5);
  PointCloud wall;
  for (int x = 0; x < 5; ++x) {
    for (int z = 0; z < 5; ++z) {
      wall.emplace_back(0.05F + 0.1F * static_cast<float>(x), 0.25F,
                        0.05F + 0.1F * static_cast<float>(z));
    }
  }
  tilted.addScan(wall);
  estimator.reset(tilted);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  const auto third = estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  ASSERT_TRUE(third.has_value());
  EXPECT_NEAR(std::abs(third->y()), 1.0, 1e-6);
}

TEST(NormalEstimator, DistinguishesSignedZeroKeysWithoutFailing) {
  VoxelHashMap map(0.1F, 5);
  PointCloud cloud = flatGrid(0.0F);
  map.addScan(cloud);
  NormalEstimator estimator;
  estimator.reset(map);
  const auto positive = estimator.estimate(Point{0.05F, 0.05F, 0.0F});
  const auto negative = estimator.estimate(Point{0.05F, 0.05F, -0.0F});
  ASSERT_TRUE(positive.has_value());
  ASSERT_TRUE(negative.has_value());
  EXPECT_NEAR(std::abs(positive->dot(*negative)), 1.0, 1e-9);
}

TEST(NormalEstimator, IsolatedPointHasNoNormal) {
  VoxelHashMap map(0.1F, 5);
  PointCloud cloud;
  cloud.emplace_back(0.05F, 0.05F, 0.05F);
  map.addScan(cloud);
  NormalEstimator estimator;
  estimator.reset(map);
  EXPECT_FALSE(estimator.estimate(Point{0.05F, 0.05F, 0.05F}).has_value());
}

// Bitwise equality of two optional normals.
bool sameNormal(const std::optional<Eigen::Vector3d> &a,
                const std::optional<Eigen::Vector3d> &b) {
  if (a.has_value() != b.has_value()) {
    return false;
  }
  if (!a.has_value()) {
    return true;
  }
  for (int i = 0; i < 3; ++i) {
    if (std::bit_cast<std::uint64_t>((*a)[i]) !=
        std::bit_cast<std::uint64_t>((*b)[i])) {
      return false;
    }
  }
  return true;
}

// Correspondences whose map points are @p map_points, each listed twice (the
// second time in reverse order), as several scan points matching one map point
// would be. The scan side is irrelevant to the normals.
mslam::Correspondences withDuplicates(const PointCloud &map_points) {
  mslam::Correspondences correspondences;
  for (const auto &point : map_points) {
    correspondences.emplace_back(Point{}, point);
  }
  for (auto it = map_points.rbegin(); it != map_points.rend(); ++it) {
    correspondences.emplace_back(Point{}, *it);
  }
  return correspondences;
}

// estimateAll() on 4 threads gives, for every correspondence, the normal the
// per-point estimate() gives, bit for bit, including the points without one.
TEST(NormalEstimator, EstimateAllMatchesPerPointEstimates) {
  VoxelHashMap map(0.1F, 5);
  PointCloud cloud = test::sampleRoom(200.0F, 3, 2.0F);
  // Isolated points: no normal.
  cloud.emplace_back(20.05F, 20.05F, 20.05F);
  cloud.emplace_back(-20.05F, 20.05F, 20.05F);
  map.addScan(cloud);
  const PointCloud map_points = map.getPointCloudRepresentation();
  ASSERT_GT(map_points.size(), 1000U);

  // Two batches: the second overlaps the first (cache reuse) and adds points.
  const std::size_t half = map_points.size() / 2;
  const PointCloud first(map_points.begin(),
                         map_points.begin() +
                             static_cast<std::ptrdiff_t>(half));
  const PointCloud second(map_points.begin() +
                              static_cast<std::ptrdiff_t>(half / 2),
                          map_points.end());

  NormalEstimator reference;
  reference.reset(map);
  NormalEstimator parallel;
  parallel.reset(map);
  const mslam::ParallelExecutor executor(4);
  std::vector<std::uint32_t> slots;

  std::size_t without_normal = 0;
  for (const auto *batch : {&first, &second}) {
    const auto correspondences = withDuplicates(*batch);
    parallel.estimateAll(correspondences, slots, &executor);
    ASSERT_EQ(slots.size(), correspondences.size());
    for (std::size_t i = 0; i < correspondences.size(); ++i) {
      const auto expected = reference.estimate(correspondences[i].second);
      without_normal += expected.has_value() ? 0 : 1;
      ASSERT_TRUE(sameNormal(parallel.normal(slots[i]), expected))
          << "correspondence " << i;
    }
    EXPECT_EQ(parallel.cachedCount(), reference.cachedCount());
  }
  EXPECT_EQ(parallel.cachedCount(), map_points.size());
  EXPECT_GT(without_normal, 0U);

  // estimate() reads the same cache: no new entry, same value.
  const auto again = parallel.estimate(map_points.front());
  EXPECT_EQ(parallel.cachedCount(), map_points.size());
  EXPECT_TRUE(sameNormal(again, reference.estimate(map_points.front())));
}

TEST(NormalEstimator, EstimateAllWithoutExecutorAndAfterReset) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));
  NormalEstimator estimator;
  estimator.reset(map);

  std::vector<std::uint32_t> slots{7, 7, 7, 7};
  estimator.estimateAll({}, slots);
  EXPECT_TRUE(slots.empty());

  const mslam::Correspondences correspondences{
      {Point{}, Point{0.25F, 0.25F, 0.25F}},
      {Point{}, Point{0.25F, 0.25F, 0.25F}}};
  estimator.estimateAll(correspondences, slots);
  ASSERT_EQ(slots.size(), 2U);
  EXPECT_EQ(slots[0], slots[1]);
  EXPECT_EQ(estimator.cachedCount(), 1U);
  ASSERT_TRUE(estimator.normal(slots[0]).has_value());
  EXPECT_NEAR(std::abs(estimator.normal(slots[0])->z()), 1.0, 1e-6);

  estimator.reset(map);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  estimator.estimateAll(correspondences, slots);
  EXPECT_EQ(slots[0], 0U);
}

// A map that keeps no content version (the IMap default): nothing derived from
// it may be reused. It delegates to a VoxelHashMap.
class UnversionedMap : public IMap {
public:
  UnversionedMap() : inner_(0.1F, 5) {}
  PointCloud addScan(const PointCloud &scan) override {
    return inner_.addScan(scan);
  }
  Neighbor getClosestNeighbor(const Point &query) const override {
    return inner_.getClosestNeighbor(query);
  }
  std::size_t findClosestNeighbors(const Point &query,
                                   std::span<Neighbor> out) const override {
    return inner_.findClosestNeighbors(query, out);
  }
  const PointCloud &getPointCloudRepresentation() const override {
    return inner_.getPointCloudRepresentation();
  }
  void clear() override { inner_.clear(); }

private:
  VoxelHashMap inner_;
};

constexpr std::size_t kNoCap = std::numeric_limits<std::size_t>::max();

// The cache outlives begin() while the map is the same object at the same
// content version: the values and the count stay, nothing is recomputed.
TEST(NormalEstimator, BeginKeepsTheCacheForTheSameMapAndVersion) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));

  NormalEstimator estimator;
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  const Point query{0.25F, 0.25F, 0.25F};
  const auto first = estimator.estimate(query);
  ASSERT_TRUE(first.has_value());
  ASSERT_EQ(estimator.cachedCount(), 1U);

  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Kept);
  EXPECT_EQ(estimator.cachedCount(), 1U);
  EXPECT_TRUE(sameNormal(estimator.estimate(query), first));
  EXPECT_EQ(estimator.cachedCount(), 1U); // a hit, not a new entry

  // Freezing does not change the content: still kept.
  map.freeze();
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Kept);
  EXPECT_EQ(estimator.cachedCount(), 1U);
  // So does a call that inserts nothing (every voxel is full).
  map.unfreeze();
  VoxelHashMap one_per_voxel(0.1F, 1);
  one_per_voxel.addScan(flatGrid(0.25F));
  estimator.begin(one_per_voxel, kNoCap);
  estimator.estimate(query);
  ASSERT_EQ(estimator.cachedCount(), 1U);
  EXPECT_TRUE(one_per_voxel.addScan(flatGrid(0.25F)).empty());
  EXPECT_EQ(estimator.begin(one_per_voxel, kNoCap),
            NormalEstimator::Begin::Kept);
  EXPECT_EQ(estimator.cachedCount(), 1U);
}

TEST(NormalEstimator, BeginDropsTheCacheWhenTheMapContentChanges) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));
  NormalEstimator estimator;
  estimator.begin(map, kNoCap);
  const Point query{0.25F, 0.25F, 0.25F};
  ASSERT_TRUE(estimator.estimate(query).has_value());
  ASSERT_EQ(estimator.cachedCount(), 1U);

  // Inserting points changes what a search sees.
  PointCloud more;
  more.emplace_back(5.05F, 5.05F, 5.05F);
  ASSERT_EQ(map.addScan(more).size(), 1U);
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);

  // Erasing voxels does as well (a prune that removes something).
  estimator.estimate(query);
  ASSERT_EQ(estimator.cachedCount(), 1U);
  map.prune(Point{0.0F, 0.0F, 0.0F}, 1.0F, 0);
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);

  // And the search radius (a normal reads the neighbourhood).
  estimator.estimate(query);
  ASSERT_EQ(estimator.cachedCount(), 1U);
  map.setNumAdjacentVoxelSearch(2);
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);
}

TEST(NormalEstimator, BeginDropsTheCacheForAnotherMapEvenWithEqualContent) {
  VoxelHashMap map(0.1F, 5);
  VoxelHashMap twin(0.1F, 5);
  map.addScan(flatGrid(0.25F));
  twin.addScan(flatGrid(0.25F));
  NormalEstimator estimator;
  estimator.begin(map, kNoCap);
  estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  ASSERT_EQ(estimator.cachedCount(), 1U);

  EXPECT_EQ(estimator.begin(twin, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  // Back to the first one: it is another map again.
  estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);
}

TEST(NormalEstimator, BeginNeverKeepsTheCacheOfAMapWithoutAVersion) {
  UnversionedMap map;
  map.addScan(flatGrid(0.25F));
  ASSERT_FALSE(map.contentVersion().has_value());
  NormalEstimator estimator;
  estimator.begin(map, kNoCap);
  ASSERT_TRUE(estimator.estimate(Point{0.25F, 0.25F, 0.25F}).has_value());
  ASSERT_EQ(estimator.cachedCount(), 1U);
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);
}

// A map built at the address of a destroyed one is a different map: versions
// come from one process-wide counter, so the pointer alone would not do.
TEST(NormalEstimator, BeginDropsTheCacheForANewMapAtTheSameAddress) {
  std::optional<VoxelHashMap> storage;
  storage.emplace(0.1F, 5);
  storage->addScan(flatGrid(0.25F)); // a floor: normals along z
  const VoxelHashMap *const address = &*storage;
  const Point query{0.25F, 0.25F, 0.25F};

  NormalEstimator estimator;
  estimator.begin(*storage, kNoCap);
  const auto floor_normal = estimator.estimate(query);
  ASSERT_TRUE(floor_normal.has_value());
  EXPECT_NEAR(std::abs(floor_normal->z()), 1.0, 1e-6);

  storage.emplace(0.1F, 5); // destroys the first map, builds the second
  ASSERT_EQ(&*storage, address);
  PointCloud wall; // the same query point, now on a wall: normals along y
  for (int x = 0; x < 5; ++x) {
    for (int z = 0; z < 5; ++z) {
      wall.emplace_back(0.05F + 0.1F * static_cast<float>(x), 0.25F,
                        0.05F + 0.1F * static_cast<float>(z));
    }
  }
  storage->addScan(wall);

  EXPECT_EQ(estimator.begin(*storage, kNoCap), NormalEstimator::Begin::Reset);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  const auto wall_normal = estimator.estimate(query);
  ASSERT_TRUE(wall_normal.has_value());
  EXPECT_NEAR(std::abs(wall_normal->y()), 1.0, 1e-6);
}

// The cap is checked at begin() only: above it the cache is dropped, at it the
// cache stays.
TEST(NormalEstimator, BeginDropsTheCacheAboveTheCap) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));
  NormalEstimator estimator;
  estimator.begin(map, 3);
  for (int i = 0; i < 3; ++i) {
    estimator.estimate(
        Point{0.05F + 0.1F * static_cast<float>(i), 0.25F, 0.25F});
  }
  ASSERT_EQ(estimator.cachedCount(), 3U);
  EXPECT_EQ(estimator.begin(map, 3), NormalEstimator::Begin::Kept);
  EXPECT_EQ(estimator.cachedCount(), 3U);

  estimator.estimate(Point{0.35F, 0.25F, 0.25F});
  ASSERT_EQ(estimator.cachedCount(), 4U); // never trimmed mid-registration
  EXPECT_EQ(estimator.begin(map, 3), NormalEstimator::Begin::ResetOverCap);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  // The cache works again, and is kept below the cap.
  estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  EXPECT_EQ(estimator.begin(map, 3), NormalEstimator::Begin::Kept);
  EXPECT_EQ(estimator.cachedCount(), 1U);
}

TEST(NormalEstimator, ResetStillDropsTheCacheOfAnUnchangedMap) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(flatGrid(0.25F));
  NormalEstimator estimator;
  estimator.begin(map, kNoCap);
  estimator.estimate(Point{0.25F, 0.25F, 0.25F});
  ASSERT_EQ(estimator.cachedCount(), 1U);
  estimator.reset(map);
  EXPECT_EQ(estimator.cachedCount(), 0U);
  // reset() records the version: an empty cache is kept for the same content.
  EXPECT_EQ(estimator.begin(map, kNoCap), NormalEstimator::Begin::Kept);
}

TEST(NormalEstimator, MemoryBytesGrowsWithTheCache) {
  VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(200.0F, 3, 2.0F));
  NormalEstimator estimator;
  estimator.begin(map, kNoCap);
  EXPECT_EQ(estimator.memoryBytes(), 0U);
  const PointCloud points = map.getPointCloudRepresentation();
  for (const Point &point : points) {
    estimator.estimate(point);
  }
  ASSERT_EQ(estimator.cachedCount(), points.size());
  // At least the normals themselves.
  EXPECT_GE(estimator.memoryBytes(),
            points.size() * sizeof(std::optional<Eigen::Vector3d>));
}

} // namespace
