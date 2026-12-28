#include "mslam/slam/NormalEstimator.hh"
#include <Eigen/Eigenvalues>
#include <array>
#include <limits>

namespace mslam {

namespace {

// Minimum new map points per task in fillMissing() (each costs a 5-NN search
// and a 3x3 eigen-solve). Lists shorter than twice this run inline. 16 beat 32
// and 64 on living_room_garden at 4 threads, because the short lists of the
// later registration rounds then still run in parallel; 8 was no better (study:
// docs/engineering_notes.md, "Threads (oneTBB)").
constexpr std::size_t kNormalGrain = 16;

} // namespace

NormalEstimator::Estimate NormalEstimator::estimate(const IMap &map,
                                                    const Point &point) {
  std::array<IMap::Neighbor, kNeighbors> neighbors;
  const std::size_t count = map.findClosestNeighbors(point, neighbors);
  const auto normal = fromNeighbors(std::span(neighbors.data(), count));
  if (!normal) {
    return {};
  }
  return {normal->cast<float>(), count == kNeighbors};
}

void NormalEstimator::fillMissing(const IMap &map,
                                  Correspondences &correspondences,
                                  const ParallelExecutor *executor) {
  missing_.clear();
  for (std::size_t i = 0; i < correspondences.size(); ++i) {
    if (correspondences[i].nearest.normal.isZero(0.0F)) {
      missing_.push_back(static_cast<std::uint32_t>(i));
    }
  }

  // Each index writes only its own estimate.
  estimates_.resize(missing_.size());
  const auto fill = [&](std::size_t begin, std::size_t end) {
    for (std::size_t k = begin; k < end; ++k) {
      estimates_[k] = estimate(map, correspondences[missing_[k]].nearest.point);
    }
  };
  if (executor == nullptr) {
    fill(0, missing_.size());
  } else {
    executor->forRange(missing_.size(), kNormalGrain, fill);
  }

  for (std::size_t k = 0; k < missing_.size(); ++k) {
    IMap::ClosestNeighbor &nearest = correspondences[missing_[k]].nearest;
    nearest.normal = estimates_[k].normal;
    if (estimates_[k].complete) {
      map.storeNormal(nearest.id, nearest.normal);
    }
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
