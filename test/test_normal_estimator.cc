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

  const auto estimate =
      NormalEstimator::estimate(map, Point{0.25F, 0.25F, 0.25F});
  EXPECT_TRUE(estimate.complete);
  EXPECT_NEAR(std::abs(estimate.normal.z()), 1.0F, 1e-6F);
}

bool sameBits(const Eigen::Vector3f &a, const Eigen::Vector3f &b) {
  for (int i = 0; i < 3; ++i) {
    if (std::bit_cast<std::uint32_t>(a[i]) !=
        std::bit_cast<std::uint32_t>(b[i])) {
      return false;
    }
  }
  return true;
}

// One correspondence per point of @p queries, with what a search of the map
// gives for it. The scan side is irrelevant to the normals.
mslam::Correspondences matchesOf(const IMap &map, const PointCloud &queries) {
  mslam::Correspondences correspondences;
  for (const auto &query : queries) {
    correspondences.push_back({Point{}, map.getClosestNeighbor(query)});
  }
  return correspondences;
}

// The normal fillMissing() gives the map point at @p query.
Eigen::Vector3f usedNormal(const IMap &map, const Point &query) {
  auto correspondences = matchesOf(map, {query});
  NormalEstimator estimator;
  estimator.fillMissing(map, correspondences);
  return correspondences.front().nearest.normal;
}

// Three points of a floor around the origin of its voxel, at z = 0.55.
PointCloud threeFloorPoints() {
  return {Point{0.55F, 0.55F, 0.55F}, Point{0.62F, 0.55F, 0.55F},
          Point{0.55F, 0.62F, 0.55F}};
}

TEST(NormalEstimator, ANormalIsComputedOnceAndStaysWhenCloserPointsCome) {
  const Point query{0.55F, 0.55F, 0.55F};
  PointCloud floor = threeFloorPoints();
  floor.emplace_back(0.62F, 0.62F, 0.55F);
  floor.emplace_back(0.48F, 0.55F, 0.55F);
  // Much closer to the query than the floor's points, and on a wall.
  PointCloud wall;
  for (const float x : {0.54F, 0.56F}) {
    for (const float z : {0.53F, 0.57F}) {
      wall.emplace_back(x, 0.55F, z);
    }
  }

  VoxelHashMap map(0.1F, 5);
  map.addScan(floor);
  const Eigen::Vector3f first = usedNormal(map, query);
  EXPECT_NEAR(std::abs(first.z()), 1.0F, 1e-5F);
  EXPECT_TRUE(sameBits(map.getClosestNeighbor(query).normal, first));

  map.addScan(wall);
  EXPECT_TRUE(sameBits(usedNormal(map, query), first));

  // A map that had all the points from the start gives another one.
  VoxelHashMap fresh(0.1F, 5);
  fresh.addScan(floor);
  fresh.addScan(wall);
  const Eigen::Vector3f other = usedNormal(fresh, query);
  EXPECT_LT(std::abs(other.dot(first)), 0.9F);
}

TEST(NormalEstimator, ANormalFromFewerThanFiveNeighborsIsUsedButNotStored) {
  const Point query{0.55F, 0.55F, 0.55F};
  VoxelHashMap map(0.1F, 5);
  map.addScan(threeFloorPoints());
  for (const Point &next :
       {Point{0.62F, 0.62F, 0.55F}, Point{0.48F, 0.55F, 0.55F}}) {
    // With 3, then 4.
    const auto estimate = NormalEstimator::estimate(map, query);
    EXPECT_FALSE(estimate.complete);
    EXPECT_NEAR(std::abs(usedNormal(map, query).z()), 1.0F, 1e-5F);
    EXPECT_TRUE(map.getClosestNeighbor(query).normal.isZero(0.0F));
    map.addScan({next});
  }
  const Eigen::Vector3f normal = usedNormal(map, query);
  EXPECT_NEAR(std::abs(normal.z()), 1.0F, 1e-5F);
  EXPECT_TRUE(sameBits(map.getClosestNeighbor(query).normal, normal));
}

TEST(NormalEstimator, IsolatedPointHasNoNormal) {
  VoxelHashMap map(0.1F, 5);
  const Point point{0.05F, 0.05F, 0.05F};
  map.addScan({point});
  const auto estimate = NormalEstimator::estimate(map, point);
  EXPECT_TRUE(estimate.normal.isZero(0.0F));
  EXPECT_FALSE(estimate.complete);
  EXPECT_TRUE(usedNormal(map, point).isZero(0.0F));
  EXPECT_TRUE(map.getClosestNeighbor(point).normal.isZero(0.0F));
}

// fillMissing() on 4 threads gives, for every correspondence, the bits it gives
// on 1: with points matched twice and points without a normal among them.
TEST(NormalEstimator, FillMissingDoesNotDependOnTheThreadCount) {
  PointCloud cloud = test::sampleRoom(200.0F, 3, 2.0F);
  // Isolated points: no normal.
  cloud.emplace_back(20.05F, 20.05F, 20.05F);
  cloud.emplace_back(-20.05F, 20.05F, 20.05F);
  VoxelHashMap one(0.1F, 5);
  VoxelHashMap four(0.1F, 5);
  one.addScan(cloud);
  four.addScan(cloud);
  const PointCloud map_points = one.getPointCloudRepresentation();
  ASSERT_GT(map_points.size(), 1000U);

  // Two batches, each point twice: the second overlaps the first (normals
  // already stored) and adds points.
  const auto half = static_cast<std::ptrdiff_t>(map_points.size() / 2);
  PointCloud first(map_points.begin(), map_points.begin() + half);
  PointCloud second(map_points.begin() + half / 2, map_points.end());
  const mslam::ParallelExecutor executor(4);
  NormalEstimator sequential;
  NormalEstimator parallel;
  std::size_t without_normal = 0;
  for (PointCloud *batch : {&first, &second}) {
    const PointCloud once = *batch;
    batch->insert(batch->end(), once.rbegin(), once.rend());
    auto expected = matchesOf(one, *batch);
    auto actual = matchesOf(four, *batch);
    sequential.fillMissing(one, expected);
    parallel.fillMissing(four, actual,
                         mslam::ParallelExecutor::available() ? &executor
                                                              : nullptr);
    for (std::size_t i = 0; i < expected.size(); ++i) {
      const Eigen::Vector3f normal = expected[i].nearest.normal;
      without_normal += normal.isZero(0.0F) ? 1U : 0U;
      ASSERT_TRUE(sameBits(actual[i].nearest.normal, normal))
          << "correspondence " << i;
      // The map was not changed since, so the estimate is the same.
      ASSERT_TRUE(sameBits(
          normal,
          NormalEstimator::estimate(one, expected[i].nearest.point).normal));
    }
  }
  EXPECT_GT(without_normal, 0U);
}

// A map that keeps no normals: the IMap default. It delegates to a
// VoxelHashMap.
class MapWithoutNormals : public IMap {
public:
  MapWithoutNormals() : inner_(0.1F, 5) {}
  PointCloud addScan(const PointCloud &scan) override {
    return inner_.addScan(scan);
  }
  ClosestNeighbor getClosestNeighbor(const Point &query) const override {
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

TEST(NormalEstimator, AMapThatKeepsNoNormalsGetsThemComputedEveryTime) {
  MapWithoutNormals map;
  map.addScan(flatGrid(0.25F));
  const Point query{0.25F, 0.25F, 0.25F};
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(std::abs(usedNormal(map, query).z()), 1.0F, 1e-6F);
    EXPECT_TRUE(map.getClosestNeighbor(query).normal.isZero(0.0F));
  }
}

} // namespace
