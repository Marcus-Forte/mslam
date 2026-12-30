// How much of each scan lies on a map, for a given trajectory. A diagnostic of
// the localization work (docs/localization_history.md, Step 4e), not a test.
// The scans are deskewed and placed by the code dense_cloud uses
// (DenseCloudBuilder, no thinning); no registration runs.
//
// Synopsis: usage() below. Options and output: readme, "`bench_coverage`: how
// much of each scan lies on a map".
#include "PipelineReplay.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/PbscanIO.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/dense/DenseCloudBuilder.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"
#include "mslam/utils/CommandLine.hh"

#include <spdlog/sinks/stdout_color_sinks.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

int usage(const char *program) {
  std::fprintf(stderr,
               "usage: %s -c <config.jsonc> -t <trajectory> -m <map.ply> "
               "[--gate <m>] [--search-radius <voxels>] <recording.pbscan>\n",
               program);
  return 2;
}

struct Options {
  std::string config_path;
  std::string trajectory_path;
  std::string map_path;
  std::string recording_path;
  double gate = 0.3;
  int search_radius = 0; ///< voxels; 0: as many as the gate needs
};

/// nullopt on a malformed command line.
std::optional<Options> parseOptions(int argc, char **argv) {
  Options options;
  mslam::cli::Arguments arguments(argc, argv);
  while (arguments.next()) {
    const std::string_view argument = arguments.current();
    if (argument == "-c" || argument == "-t" || argument == "-m" ||
        argument == "--gate" || argument == "--search-radius") {
      const char *value = arguments.value();
      if (value == nullptr) {
        return std::nullopt;
      }
      if (argument == "-c") {
        options.config_path = value;
      } else if (argument == "-t") {
        options.trajectory_path = value;
      } else if (argument == "-m") {
        options.map_path = value;
      } else if (argument == "--gate") {
        options.gate = std::atof(value);
      } else {
        options.search_radius = std::atoi(value);
      }
    } else if (!argument.empty() && argument.front() == '-') {
      return std::nullopt; // a lone "-" included
    } else {
      options.recording_path = argument;
    }
  }
  if (options.config_path.empty() || options.trajectory_path.empty() ||
      options.map_path.empty() || options.recording_path.empty() ||
      !(options.gate > 0.0)) {
    return std::nullopt;
  }
  return options;
}

/// The map of --map with the config's `map.*` resolution and points per voxel,
/// searched widely enough to reach the gate.
mslam::VoxelHashMap loadMap(const Options &options,
                            const mslam::SlamConfiguration &config) {
  const auto &map_parameters = config.map_parameters;
  mslam::VoxelHashMap map(map_parameters.resolution,
                          map_parameters.max_points_per_voxel);
  int search_radius = options.search_radius;
  if (search_radius == 0) {
    search_radius = static_cast<int>(std::ceil(
        options.gate / static_cast<double>(map_parameters.resolution)));
  }
  const int radius =
      std::clamp(search_radius, 1, mslam::VoxelHashMap::kMaxAdjacentVoxels);
  map.setNumAdjacentVoxelSearch(radius);
  map.addScan(mslam::readPlyPointCloud(options.map_path));
  std::fprintf(stderr, "map: %zu points, gate %.2f m, search radius %d\n",
               map.getPointCloudRepresentation().size(), options.gate, radius);
  return map;
}

/// Looks the points of one placed scan up in the map and prints its CSV row.
class CoverageReport {
public:
  CoverageReport(const mslam::VoxelHashMap &map, double gate)
      : map_(map), gate_squared_(static_cast<float>(gate * gate)) {
    std::printf("scan,points,within_gate,within_0.1,median_mm,rms_0.1_mm\n");
  }

  void add(const mslam::PointCloud &cloud) {
    distances_.clear();
    std::size_t inside = 0;
    std::size_t near = 0;
    double sum_squares = 0.0;
    for (const auto &point : cloud) {
      const auto neighbor = map_.getClosestNeighbor(point);
      if (neighbor.squared_distance == std::numeric_limits<float>::max()) {
        continue;
      }
      inside += neighbor.squared_distance <= gate_squared_;
      if (neighbor.squared_distance <= 0.01F) {
        ++near;
        sum_squares += static_cast<double>(neighbor.squared_distance);
      }
      distances_.push_back(std::sqrt(neighbor.squared_distance));
    }
    double median = std::numeric_limits<double>::quiet_NaN();
    if (!distances_.empty()) {
      const auto middle = distances_.begin() + distances_.size() / 2;
      std::nth_element(distances_.begin(), middle, distances_.end());
      median = 1e3 * static_cast<double>(*middle);
    }
    const double size = cloud.empty() ? 1.0 : double(cloud.size());
    const double rms = near == 0 ? std::numeric_limits<double>::quiet_NaN()
                                 : 1e3 * std::sqrt(sum_squares / double(near));
    std::printf("%zu,%zu,%.4f,%.4f,%.1f,%.2f\n", scan_++, cloud.size(),
                double(inside) / size, double(near) / size, median, rms);
  }

private:
  const mslam::VoxelHashMap &map_;
  float gate_squared_;
  std::size_t scan_ = 0;
  std::vector<float> distances_; ///< of the current scan
};

void run(const Options &options) {
  const auto config = mslam::replay::loadSlamConfig(options.config_path);
  const mslam::VoxelHashMap map = loadMap(options, config);

  const auto parameters = mslam::DenseCloudParameters::fromConfig(config);
  const auto trajectory = mslam::loadTrajectory(options.trajectory_path);
  auto logger = spdlog::stderr_color_mt("bench_coverage");
  logger->set_level(spdlog::level::warn);

  CoverageReport report(map, options.gate);
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&report](const mslam::PointCloud &cloud) { report.add(cloud); }, logger);
  mslam::replayRecording(
      options.recording_path,
      [&builder](const msensor::IMUData &imu) { builder.pushImu(imu); },
      [&builder](mslam::Scan &&scan) { builder.pushScan(std::move(scan)); });
  builder.finish();
  std::fprintf(stderr, "scans %zu with pose of %zu, unmatched rows %zu\n",
               builder.stats().scans_with_pose, builder.stats().scans,
               builder.unmatchedRows());
}

} // namespace

int main(int argc, char **argv) {
  const auto options = parseOptions(argc, argv);
  if (!options) {
    return usage(argv[0]);
  }
  try {
    run(*options);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
  return 0;
}
