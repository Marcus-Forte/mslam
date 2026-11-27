// Replays a flat recording (FlatRecording.hh) synchronously through SlamPipeline, the way
// test/bench_slam.cc replays a .pbscan. Built for WebAssembly (node, see wasm/CMakeLists.txt) and,
// as replay_flat, natively to check the flat path against bench_slam.
//
//   replay config.jsonc recording.flat [repeats]
//
// Odometry or pose-graph strategy as the config says. Prints the final pose in the frame of the
// run (9 digits), like bench_slam. Single-threaded: slam.num_threads must be 1 (the WebAssembly
// build has no threads).

#include "FlatRecording.hh"

#include "mslam/config/JsonConfig.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"

#include <spdlog/spdlog.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <memory>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double toMs(std::chrono::nanoseconds duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}

/// One pass over the recording. Scans wait in file order until the IMU stream has reached their
/// end (or the recording ends), as in bench_slam and the live loop.
void replayOnce(const mslam::SlamConfiguration &config, const char *recording_path,
                const std::shared_ptr<spdlog::logger> &logger, int run) {
  auto map = std::make_shared<mslam::VoxelHashMap>(config.map_parameters.resolution,
                                                   config.map_parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
  mslam::Slam slam(logger, config, map);
  mslam::NullSlamOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);

  std::FILE *file = std::fopen(recording_path, "rb");
  if (file == nullptr) {
    throw std::runtime_error(std::string("cannot open ") + recording_path);
  }
  struct Closer {
    std::FILE *file;
    ~Closer() { std::fclose(file); }
  } closer{file};

  mslam::flat::Reader reader(file);
  std::deque<mslam::Scan> pending;
  const auto drain = [&](bool flush) {
    while (!pending.empty() && (flush || pipeline.imuCovers(pending.front()))) {
      pipeline.processSyncedScan(pending.front());
      pending.pop_front();
    }
  };

  const auto wall_start = Clock::now();
  mslam::flat::Record record;
  std::size_t records = 0;
  while (reader.next(record)) {
    ++records;
    if (record.kind == mslam::flat::Kind::Imu) {
      pipeline.pushImu(record.imu);
      drain(false);
    } else if (!record.scan.points.empty()) {
      pending.push_back(std::move(record.scan));
      record.scan = {};
      drain(false);
    }
  }
  drain(true);
  pipeline.finish(); // pose graph only: seal the last keyframe, drain
  const double total_ms =
      toMs(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - wall_start));

  const auto &timings = pipeline.timings();
  const auto pose = slam.getPose();
  std::printf("run %d records=%zu scans=%zu total=%.1f ms | preprocess=%.1f register=%.1f "
              "map_insert=%.1f predict=%.1f | pose=[%.9f %.9f %.9f %.9f %.9f %.9f]\n",
              run, records, timings.scans, total_ms, toMs(timings.preprocess),
              toMs(timings.update), toMs(timings.map_insert), toMs(timings.predict), pose[0],
              pose[1], pose[2], pose[3], pose[4], pose[5]);
  const auto &stats = slam.registrationStats();
  std::printf("  registration: imu_path=%zu dead_reckoning=%zu lidar_only=%zu | first round "
              "(n=%zu) mean %.3f mm / %.3f mrad | preintegrated %.3f s\n",
              stats.imu_scans, stats.dead_reckoning_scans, stats.lidar_only_scans,
              stats.first_round_scans, stats.meanFirstRoundTranslationMm(),
              stats.meanFirstRoundRotationMrad(), stats.preintegrated_seconds);
}

} // namespace

int main(int argc, char **argv) {
  if (argc < 3 || argc > 4) {
    std::fprintf(stderr, "usage: %s config.jsonc recording.flat [repeats]\n", argv[0]);
    return 1;
  }
  const int repeats = argc == 4 ? std::atoi(argv[3]) : 1;
  if (repeats < 1) {
    std::fprintf(stderr, "error: repeats must be at least 1\n");
    return 1;
  }

  try {
    mslam::JsonConfig json_config(argv[1]);
    json_config.load();
    const auto config = json_config.getConfig();
    if (config.parameters.num_threads != 1) {
      std::fprintf(stderr, "error: the WebAssembly replay is single-threaded (slam.num_threads 1)\n");
      return 1;
    }
    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);
    for (int run = 0; run < repeats; ++run) {
      replayOnce(config, argv[2], logger, run);
    }
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
  return 0;
}
