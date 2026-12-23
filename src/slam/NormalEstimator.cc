#include "mslam/slam/NormalEstimator.hh"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <bit>
#include <limits>

namespace mslam {

NormalEstimator::NormalEstimator(int num_neighbors)
    : num_neighbors_(std::clamp(num_neighbors, 0, kMaxNeighbors)) {}

namespace {

// Minimum new map points per task in estimateAll() (each costs a 5-NN search
// and a 3x3 eigen-solve). Lists shorter than twice this run inline. 16 beat 32
// and 64 on living_room_garden at 4 threads, because the short lists of the
// later registration rounds then still run in parallel; 8 was no better (study:
// docs/engineering_notes.md, "Threads (oneTBB)").
constexpr std::size_t kNormalGrain = 16;

} // namespace

void NormalEstimator::reset(const IMap &map) {
  map_ = &map;
  version_ = map.contentVersion();
  cache_.clear();
  normals_.clear();
}

NormalEstimator::Begin NormalEstimator::begin(const IMap &map,
                                              std::size_t max_cached_entries) {
  const auto version = map.contentVersion();
  if (map_ != &map || !version.has_value() || version != version_) {
    reset(map);
    return Begin::Reset;
  }
  if (cache_.size() > max_cached_entries) {
    reset(map);
    return Begin::ResetOverCap;
  }
  return Begin::Kept;
}

std::size_t NormalEstimator::memoryBytes() const {
  // robin_map's bucket: the stored pair plus a 16-bit distance and a flag,
  // padded to the pair's alignment (measured: 20 bytes for a 16-byte pair).
  constexpr std::size_t kBucketBytes =
      sizeof(std::pair<MapPointKey, std::uint32_t>) + sizeof(std::uint32_t);
  return normals_.capacity() * sizeof(std::optional<Eigen::Vector3d>) +
         cache_.bucket_count() * kBucketBytes;
}

NormalEstimator::MapPointKey NormalEstimator::keyOf(const Point &point) {
  return {std::bit_cast<std::uint32_t>(point.x),
          std::bit_cast<std::uint32_t>(point.y),
          std::bit_cast<std::uint32_t>(point.z)};
}

std::optional<Eigen::Vector3d>
NormalEstimator::compute(const Point &query) const {
  std::array<IMap::Neighbor, kMaxNeighbors> neighbors;
  const auto count = map_->findClosestNeighbors(
      query,
      std::span(neighbors.data(), static_cast<std::size_t>(num_neighbors_)));
  return fromNeighbors(std::span(neighbors.data(), count));
}

std::optional<Eigen::Vector3d> NormalEstimator::estimate(const Point &query) {
  const auto slot = static_cast<std::uint32_t>(normals_.size());
  auto [it, inserted] = cache_.try_emplace(keyOf(query), slot);
  if (inserted) {
    normals_.push_back(compute(query));
  }
  return normals_[it->second];
}

void NormalEstimator::estimateAll(const Correspondences &correspondences,
                                  std::vector<std::uint32_t> &slots,
                                  const ParallelExecutor *executor) {
  // Phase 1, sequential: resolve every slot and allocate the new ones, so
  // normals_ is not resized while phase 2 writes into it.
  slots.resize(correspondences.size());
  pending_.clear();
  for (std::size_t i = 0; i < correspondences.size(); ++i) {
    const Point &map_point = correspondences[i].second;
    const auto slot = static_cast<std::uint32_t>(normals_.size());
    auto [it, inserted] = cache_.try_emplace(keyOf(map_point), slot);
    if (inserted) {
      normals_.emplace_back();
      pending_.emplace_back(map_point, slot);
    }
    slots[i] = it->second;
  }

  // Phase 2: each new slot is written by exactly one index.
  const auto fill = [this](std::size_t begin, std::size_t end) {
    for (std::size_t i = begin; i < end; ++i) {
      const auto &[point, slot] = pending_[i];
      normals_[slot] = compute(point);
    }
  };
  if (executor == nullptr) {
    fill(0, pending_.size());
  } else {
    executor->forRange(pending_.size(), kNormalGrain, fill);
  }
}

// PCA: the eigenvector of the smallest eigenvalue of the covariance.
std::optional<Eigen::Vector3d>
NormalEstimator::fromNeighbors(std::span<const IMap::Neighbor> neighbors) {
  const std::size_t count = neighbors.size();
  if (count < 3) {
    return std::nullopt;
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < count; ++i) {
    const Point &p = neighbors[i].first;
    centroid += Eigen::Vector3d{p.x, p.y, p.z};
  }
  centroid /= static_cast<double>(count);

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < count; ++i) {
    const Point &p = neighbors[i].first;
    const Eigen::Vector3d centered = Eigen::Vector3d{p.x, p.y, p.z} - centroid;
    covariance.noalias() += centered * centered.transpose();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
  solver.computeDirect(covariance, Eigen::ComputeEigenvectors);
  if (solver.info() != Eigen::Success) {
    return std::nullopt;
  }

  const Eigen::Vector3d first = solver.eigenvectors().col(0);
  const double norm = first.norm();
  if (norm <= std::numeric_limits<double>::epsilon()) {
    return std::nullopt;
  }
  return Eigen::Vector3d(first / norm);
}

} // namespace mslam
