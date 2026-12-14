// How much of each scan lies on a map, for a given trajectory. A diagnostic of
// the localization work (docs/localization_history.md, Step 4e), not a test.
//
//   bench_coverage -c <config.jsonc> -t <trajectory.tum|csv> -m <map.ply>
//                  [--gate <m>] [--search-radius <voxels>] <recording.pbscan>
//
// Every scan of the recording that has a pose in the trajectory is deskewed as
// `dense_cloud` does (same code, no thinning), placed at its pose, and each
// point is looked up in the map (a VoxelHashMap of the config's `map.*`
// resolution and points per voxel, built from the PLY). One CSV row per scan on
// stdout, in the order of the recording:
//
//   scan,points,within_gate,within_0.1,median_mm,rms_0.1_mm
//
// `within_gate` is the fraction of the scan's points whose nearest map point is
// at most --gate away (default 0.3 m, the registration gate; the search radius
// of the map is raised to ceil(gate / resolution) voxels so that the gate is
// really reached, `--search-radius` overrides it), `within_0.1` the same for
// 0.1 m, `median_mm` the median nearest distance of the points that have one
// inside the search neighbourhood, `rms_0.1_mm` the root mean square of the
// nearest distances of the points within 0.1 m (a point-to-point fit of the
// scan at its pose; differences between two trajectories of the same scans are
// meaningful, the level is not: it is dominated by the map's point spacing).
// It answers "is the sensor still inside the
// mapped area at this scan", independently of any registration: feed it the
// trajectory of a mapping run moved into the map's frame, or a localization
// run's own.
#include "mslam/config/JsonConfig.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/DenseCloud.hh"
#include "mslam/slam/DenseCloudExport.hh"
#include "mslam/slam/PointCloudIO.hh"

#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <string>
#include <vector>

namespace {

int usage(const char *program) {
  std::fprintf(stderr,
               "usage: %s -c <config.jsonc> -t <trajectory> -m <map.ply> "
               "[--gate <m>] [--search-radius <voxels>] <recording.pbscan>\n",
               program);
  return 2;
}

} // namespace

int main(int argc, char **argv) {
  std::string config_path, trajectory_path, map_path, recording_path;
  double gate = 0.3;
  int search_radius = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto value = [&]() -> const char * {
      if (i + 1 >= argc) {
        std::exit(usage(argv[0]));
      }
      return argv[++i];
    };
    if (arg == "-c") {
      config_path = value();
    } else if (arg == "-t") {
      trajectory_path = value();
    } else if (arg == "-m") {
      map_path = value();
    } else if (arg == "--gate") {
      gate = std::atof(value());
    } else if (arg == "--search-radius") {
      search_radius = std::atoi(value());
    } else if (!arg.empty() && arg[0] == '-') {
      return usage(argv[0]);
    } else {
      recording_path = arg;
    }
  }
  if (config_path.empty() || trajectory_path.empty() || map_path.empty() ||
      recording_path.empty() || !(gate > 0.0)) {
    return usage(argv[0]);
  }
  try {
    mslam::JsonConfig json(config_path);
    json.load();
    const auto config = json.getConfig();
    const auto &map_parameters = config.map_parameters;
    mslam::VoxelHashMap map(map_parameters.resolution,
                            map_parameters.max_points_per_voxel);
    if (search_radius == 0) {
      search_radius = static_cast<int>(
          std::ceil(gate / static_cast<double>(map_parameters.resolution)));
    }
    map.setNumAdjacentVoxelSearch(
        std::clamp(search_radius, 1, mslam::VoxelHashMap::kMaxAdjacentVoxels));
    map.addScan(mslam::readPlyPointCloud(map_path));
    std::fprintf(
        stderr, "map: %zu points, gate %.2f m, search radius %d\n",
        map.getPointCloudRepresentation().size(), gate,
        std::clamp(search_radius, 1, mslam::VoxelHashMap::kMaxAdjacentVoxels));

    const auto parameters = mslam::DenseCloudParameters::fromConfig(config);
    const auto trajectory = mslam::loadTrajectory(trajectory_path);
    auto logger = spdlog::stderr_color_mt("bench_coverage");
    logger->set_level(spdlog::level::warn);

    const float gate_squared = static_cast<float>(gate * gate);
    std::size_t scan = 0;
    std::vector<float> distances;
    std::printf("scan,points,within_gate,within_0.1,median_mm,rms_0.1_mm\n");
    mslam::DenseCloudBuilder builder(
        parameters, trajectory,
        [&](const mslam::PointCloud &cloud) {
          distances.clear();
          std::size_t inside = 0;
          std::size_t near = 0;
          double sum_squares = 0.0;
          for (const auto &point : cloud) {
            const auto neighbor = map.getClosestNeighbor(point);
            if (neighbor.second == std::numeric_limits<float>::max()) {
              continue;
            }
            inside += neighbor.second <= gate_squared;
            if (neighbor.second <= 0.01F) {
              ++near;
              sum_squares += static_cast<double>(neighbor.second);
            }
            distances.push_back(std::sqrt(neighbor.second));
          }
          double median = std::numeric_limits<double>::quiet_NaN();
          if (!distances.empty()) {
            const auto middle = distances.begin() + distances.size() / 2;
            std::nth_element(distances.begin(), middle, distances.end());
            median = 1e3 * static_cast<double>(*middle);
          }
          const double size = cloud.empty() ? 1.0 : double(cloud.size());
          const double rms = near == 0
                                 ? std::numeric_limits<double>::quiet_NaN()
                                 : 1e3 * std::sqrt(sum_squares / double(near));
          std::printf("%zu,%zu,%.4f,%.4f,%.1f,%.2f\n", scan++, cloud.size(),
                      double(inside) / size, double(near) / size, median, rms);
        },
        logger);
    mslam::replayRecording(
        recording_path,
        [&builder](const msensor::IMUData &imu) { builder.pushImu(imu); },
        [&builder](mslam::Scan &&s) { builder.pushScan(std::move(s)); });
    builder.finish();
    std::fprintf(stderr, "scans %zu with pose of %zu, unmatched rows %zu\n",
                 builder.stats().scans_with_pose, builder.stats().scans,
                 builder.unmatchedRows());
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
  return 0;
}
