#include "mslam/slam/LocalizationMapLoader.hh"

#include "mslam/map/LocalizationMap.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <memory>
#include <spdlog/fmt/fmt.h>
#include <stdexcept>
#include <tsl/robin_map.h>
#include <utility>

namespace mslam {

namespace {

constexpr std::uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

constexpr float kFloorVoxel = 0.3F;
constexpr std::size_t kMinVoxelPoints = 10;
constexpr double kPlanarRatio = 0.05;        // smallest / middle eigenvalue
constexpr std::size_t kMinPlanarVoxels = 20; // fewer: nothing is said
constexpr double kMaxTiltDeg = 10.0;
constexpr double kMinHorizontalShare = 0.05;
const double kHorizontalCos = std::cos(M_PI / 4.0);

struct Moments {
  std::size_t count = 0;
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d outer = Eigen::Matrix3d::Zero();
};

tsl::robin_map<Voxel3, Moments> floorVoxelMoments(const PointCloud &cloud) {
  tsl::robin_map<Voxel3, Moments> voxels;
  const float inverse = 1.0F / kFloorVoxel;
  for (const Point &point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    Moments &m = voxels[PointToVoxel(point, inverse)];
    const Eigen::Vector3d p(point.x, point.y, point.z);
    ++m.count;
    m.sum += p;
    m.outer += p * p.transpose();
  }
  return voxels;
}

/// The unit normal of a voxel with enough points in a plane's shape, folded to
/// +z; nothing otherwise.
std::optional<Eigen::Vector3d> planeNormal(const Moments &m) {
  if (m.count < kMinVoxelPoints) {
    return std::nullopt;
  }
  const double n = static_cast<double>(m.count);
  const Eigen::Vector3d mean = m.sum / n;
  const Eigen::Matrix3d covariance = m.outer / n - mean * mean.transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return std::nullopt;
  }
  const Eigen::Vector3d values = solver.eigenvalues(); // ascending
  if (!(values[1] > 0.0) || values[0] > kPlanarRatio * values[1]) {
    return std::nullopt;
  }
  Eigen::Vector3d normal = solver.eigenvectors().col(0);
  if (normal.z() < 0.0) {
    normal = -normal; // fold to +z
  }
  return normal;
}

/// Why a map with these voxel counts and this tilt does not look z-up, or
/// nothing.
std::optional<std::string> floorWarning(const FloorCheck &check) {
  const double share = static_cast<double>(check.horizontal_voxels) /
                       static_cast<double>(check.planar_voxels);
  if (share < kMinHorizontalShare) {
    return fmt::format(
        "only {} of {} planar voxels face up or down (less than {:.0f} %): "
        "the map has no floor to speak of, or it is not z-up",
        check.horizontal_voxels, check.planar_voxels,
        100.0 * kMinHorizontalShare);
  }
  if (check.mean_tilt_deg > kMaxTiltDeg) {
    return fmt::format(
        "the dominant near-horizontal surface's normal is {:.1f} deg from +z "
        "(more than {:.0f}): the map may not be z-up",
        check.mean_tilt_deg, kMaxTiltDeg);
  }
  return std::nullopt;
}

} // namespace

std::uint64_t fnv1a64(std::span<const std::byte> bytes) {
  std::uint64_t hash = kFnvOffset;
  for (const std::byte byte : bytes) {
    hash ^= static_cast<std::uint64_t>(byte);
    hash *= kFnvPrime;
  }
  return hash;
}

std::string fnv1a64HexOfFile(const std::filesystem::path &path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error(
        fmt::format("cannot open {} for hashing", path.string()));
  }
  std::uint64_t hash = kFnvOffset;
  std::array<char, 1 << 16> buffer;
  while (file) {
    file.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const auto got = static_cast<std::size_t>(file.gcount());
    for (std::size_t i = 0; i < got; ++i) {
      hash ^= static_cast<std::uint8_t>(buffer[i]);
      hash *= kFnvPrime;
    }
  }
  if (!file.eof()) {
    throw std::runtime_error(fmt::format("cannot read {}", path.string()));
  }
  return fmt::format("{:016x}", hash);
}

FloorCheck checkFloorNormal(const PointCloud &cloud) {
  const auto voxels = floorVoxelMoments(cloud);
  FloorCheck check;
  Eigen::Vector3d normal_sum = Eigen::Vector3d::Zero();
  for (const auto &[voxel, moments] : voxels) {
    const auto normal = planeNormal(moments);
    if (!normal) {
      continue;
    }
    ++check.planar_voxels;
    if (normal->z() >= kHorizontalCos) {
      ++check.horizontal_voxels;
      normal_sum += *normal;
    }
  }

  if (check.planar_voxels < kMinPlanarVoxels) {
    return check;
  }
  if (check.horizontal_voxels > 0 && normal_sum.norm() > 0.0) {
    const double c = std::clamp(normal_sum.normalized().z(), -1.0, 1.0);
    check.mean_tilt_deg = std::acos(c) * 180.0 / M_PI;
  }
  check.warning = floorWarning(check);
  return check;
}

LoadedLocalizationMap loadLocalizationMap(const SlamConfiguration &config,
                                          spdlog::logger &logger) {
  const std::filesystem::path path = config.localization.map;
  if (path.empty()) {
    throw std::runtime_error("localization.map is empty: no map to load");
  }
  PlyPointCloudFile file;
  try {
    file = readPlyPointCloudWithComments(path);
  } catch (const std::exception &error) {
    throw std::runtime_error(
        fmt::format("cannot read the map {}: {}", path.string(), error.what()));
  }
  if (file.cloud.empty()) {
    throw std::runtime_error(
        fmt::format("the map {} has no points", path.string()));
  }

  const std::size_t points_read = file.cloud.size();
  std::vector<std::string> warnings =
      mapProvenanceWarnings(file.comments, config);
  FloorCheck floor = checkFloorNormal(file.cloud);
  if (floor.warning) {
    warnings.push_back(*floor.warning);
  }
  for (const std::string &warning : warnings) {
    logger.warn("map {}: {}", path.string(), warning);
  }

  LocalizationMapParameters parameters;
  parameters.voxel_size = config.map_parameters.resolution;
  parameters.max_points_per_voxel = config.map_parameters.max_points_per_voxel;
  parameters.search_radius = config.map_parameters.search_radius;
  parameters.coarse = coarseMapParameters(
      InitialAlignerParameters::fromLocalization(config.localization), logger);

  // The file's cloud is handed to the map's build, which frees it once the map
  // is built.
  std::vector<std::shared_ptr<const PointCloud>> clouds;
  clouds.push_back(std::make_shared<const PointCloud>(std::move(file.cloud)));
  LocalizationStart start{
      .map = LocalizationMap::forStartup(std::move(clouds), parameters),
      .map_path = path.string(),
      .map_hash = fnv1a64HexOfFile(path),
      .hints = startHints(config.localization),
  };

  const auto &statistics = start.map.statistics();
  logger.info("Loaded the localization map {}: {} points read, {} kept in {} "
              "voxels of {} m, coarse {} points in {} voxels of {} m, hash "
              "fnv1a64:{}",
              path.string(), points_read, statistics.points_kept,
              statistics.voxels, config.map_parameters.resolution,
              statistics.coarse_points, statistics.coarse_voxels,
              parameters.coarse->voxel_size, start.map_hash);
  return LoadedLocalizationMap{std::move(start), std::move(warnings),
                               std::move(floor), points_read};
}

} // namespace mslam
