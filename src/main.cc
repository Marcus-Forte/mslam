#include "mslam/config/JsonConfig.hh"
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include "msensor/config/config.hh"
#include "msensor/lidar/mid360.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CameraRelay.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/SensorStatus.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/SlamRunner.hh"
#include "mslam/slam/SlamServer.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "sensors_remote_client.hh"
#include <atomic>
#include <csignal>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <getopt.h>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace {

// Queue depths requested from a remote sensor server (msensor's
// `max_queued_samples`). The IMU depth matches SensorInput's own IMU buffer, so
// the server never drops what mslam would keep. SensorInput keeps only the
// newest scan, so a deeper scan queue would be discarded on arrival.
constexpr uint32_t k_remote_imu_queue = 1000;
constexpr uint32_t k_remote_scan_queue = 5;

// Sensor link reported by the GetStatus RPC for a remote sensor server.
class RemoteSensorStatus final : public mslam::ISensorStatus {
public:
  explicit RemoteSensorStatus(std::shared_ptr<msensor::SensorsRemoteClient> c)
      : client_(std::move(c)) {}

  mslam::SensorStatus sensorStatus() const override {
    const auto scan_age = client_->lastScanAge();
    const auto imu_age = client_->lastImuAge();
    return {.link =
                mslam::classifySensorLink(client_->linkUp(), scan_age, imu_age),
            .address = client_->address(),
            .scan_age = scan_age,
            .imu_age = imu_age};
  }

private:
  std::shared_ptr<msensor::SensorsRemoteClient> client_;
};

// An on-board sensor has no link to report.
class LocalSensorStatus final : public mslam::ISensorStatus {
public:
  mslam::SensorStatus sensorStatus() const override {
    return {.link = mslam::SensorLink::NotApplicable, .address = "local"};
  }
};

// Set from the signal handler, polled by the SLAM loop.
std::atomic<bool> g_stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free,
              "the stop flag is written from a signal handler");
// The config validates against one constant and the map against the other;
// they must accept the same radii.
static_assert(mslam::MapParameters::kMaxSearchRadius ==
                  mslam::VoxelHashMap::kMaxAdjacentVoxels,
              "map.search_radius must accept exactly the radii the map does");

void onTerminationSignal(int /*signal_number*/) {
  g_stop_requested.store(true);
}

void printUsage(const char *program_name) {
  std::cout
      << "Usage: " << program_name
      << " [-c config.json] [-t trajectory.tum] [--mode mapping|localization]"
         " [--map map.ply] [--initial-pose x,y,z,heading]"
         " [--save-map map.ply] [-h]\n"
      << "  -c, --config <file>      Load SLAM configuration from JSON\n"
      << "  -t, --trajectory <file>  On exit (SIGINT/SIGTERM), write the "
         "loop-corrected trajectory in the TUM format\n"
      << "      --mode <mode>        Start mode, overrides slam.mode: "
         "mapping or localization\n"
      << "      --map <file.ply>     Map to localize in (the frame of the "
         "session that made it); overrides localization.map and implies "
         "--mode localization. A relative path is relative to the working "
         "directory\n"
      << "      --initial-pose <x,y,z,heading>\n"
         "                           Where the sensor starts in the map's "
         "frame (m, rad); overrides localization.initial_pose. Needs a "
         "localization start\n"
      << "      --save-map <file.ply>\n"
         "                           On exit (SIGINT/SIGTERM), write the "
         "accumulated map, as GetMap serves it, as a binary PLY. Allowed in "
         "every mode; not the file --map reads\n"
      << "  -h, --help               Show this help message\n";
}

// True when both paths name the same file, or would once created.
bool sameFile(const std::filesystem::path &a, const std::filesystem::path &b) {
  std::error_code ec_a;
  std::error_code ec_b;
  const auto canonical_a = std::filesystem::weakly_canonical(a, ec_a);
  const auto canonical_b = std::filesystem::weakly_canonical(b, ec_b);
  if (ec_a || ec_b) {
    return a.lexically_normal() == b.lexically_normal();
  }
  return canonical_a == canonical_b;
}

// What main() needs from the command line: the options override the config
// file, so they are applied after -c is loaded, whatever their order.
struct Options {
  std::filesystem::path config_path;
  std::filesystem::path tum_path;
  std::filesystem::path save_map_path;
  mslam::LocalizationOverrides localization;
};

enum LongOnly { kMode = 256, kMap, kInitialPose, kSaveMap };

} // namespace

static int runMslam(int argc, char **argv) {
  static const option long_options[] = {
      {"config", required_argument, nullptr, 'c'},
      {"trajectory", required_argument, nullptr, 't'},
      {"mode", required_argument, nullptr, kMode},
      {"map", required_argument, nullptr, kMap},
      {"initial-pose", required_argument, nullptr, kInitialPose},
      {"save-map", required_argument, nullptr, kSaveMap},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};

  Options options;
  int opt;
  while ((opt = getopt_long(argc, argv, "c:t:h", long_options, nullptr)) !=
         -1) {
    switch (opt) {
    case 'c':
      options.config_path = optarg;
      break;
    case 't':
      options.tum_path = optarg;
      break;
    case kMode:
      options.localization.mode = mslam::parseSlamMode(optarg);
      if (!options.localization.mode) {
        std::cerr << "error: invalid --mode " << optarg
                  << " (expected mapping or localization)\n";
        return 1;
      }
      break;
    case kMap:
      options.localization.map = optarg;
      break;
    case kInitialPose:
      options.localization.initial_pose = mslam::parseInitialPose(optarg);
      if (!options.localization.initial_pose) {
        std::cerr << "error: invalid --initial-pose " << optarg
                  << ": expected four finite numbers x,y,z,heading\n";
        return 1;
      }
      break;
    case kSaveMap:
      options.save_map_path = optarg;
      break;

    case 'h':
      printUsage(argv[0]);
      return 0;

    case '?':
      printUsage(argv[0]);
      return 1;
      break;
    }
  }

  mslam::SlamConfiguration config;
  const std::filesystem::path &slam_config_path = options.config_path;
  const std::filesystem::path &tum_path = options.tum_path;
  const std::filesystem::path &save_map_path = options.save_map_path;
  if (!slam_config_path.empty()) {
    std::cout << "Using config: " << slam_config_path.string() << std::endl;
    mslam::JsonConfig json_config(slam_config_path);
    try {
      json_config.load();
    } catch (const std::exception &error) {
      std::cerr << "error: " << error.what() << "\n";
      return 1;
    }
    config = json_config.getConfig();
  }
  try {
    mslam::applyLocalizationOverrides(config, options.localization);
  } catch (const std::exception &error) {
    std::cerr << "error: " << error.what() << "\n";
    return 1;
  }

  // --save-map: never over the map being localized in, and writable now rather
  // than after a long session. The probe does not truncate an existing file
  // (a killed session must not destroy it) and removes what it created.
  if (!save_map_path.empty()) {
    if (config.mode == mslam::SlamMode::Localization &&
        sameFile(save_map_path, config.localization.map)) {
      std::cerr << "error: --save-map " << save_map_path.string()
                << " is the map being localized in (" << config.localization.map
                << "); choose another file\n";
      return 1;
    }
    const bool existed = std::filesystem::exists(save_map_path);
    {
      std::ofstream probe(save_map_path, std::ios::binary | std::ios::app);
      if (!probe) {
        std::cerr << "error: cannot open " << save_map_path.string()
                  << " for writing\n";
        return 1;
      }
    }
    if (!existed) {
      std::error_code ignored;
      std::filesystem::remove(save_map_path, ignored);
    }
  }

  std::cout << config << std::endl;

  // The trajectory export: refuse a configuration that cannot give one, and
  // fail on an unwritable path now rather than after a long session.
  std::ofstream tum_file;
  if (!tum_path.empty()) {
    if (const auto refusal = mslam::tumExportRefusal(config)) {
      std::cerr << "error: -t: " << *refusal << "\n";
      return 1;
    }
    tum_file.open(tum_path, std::ios::trunc);
    if (!tum_file) {
      std::cerr << "error: cannot open " << tum_path << " for writing\n";
      return 1;
    }
  }

  // Create logger.
  const auto spdlog_logger = std::make_shared<spdlog::logger>(
      "mslam", std::make_shared<spdlog::sinks::stdout_color_sink_mt>());
  spdlog_logger->set_level(config.log_level);
  const auto logger = spdlog_logger;

  // Create Map interface. A localization start loads the map file first (an
  // unreadable map ends the program before the sensors and the server start)
  // and tracks in its frozen fine map; mapping starts with an empty one.
  std::optional<mslam::LoadedLocalizationMap> loaded_map;
  std::shared_ptr<mslam::IMap> map;
  if (config.mode == mslam::SlamMode::Localization) {
    loaded_map.emplace(mslam::loadLocalizationMap(config, *logger));
    map = loaded_map->start.map.registrationMap();
  } else {
    const auto voxel_map = std::make_shared<mslam::VoxelHashMap>(
        config.map_parameters.resolution,
        config.map_parameters.max_points_per_voxel);
    voxel_map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
    map = voxel_map;
  }

  // The camera relay has its own connection and thread and nothing to do with
  // the SLAM: the server forwards its frames to whoever watches.
  std::shared_ptr<mslam::CameraRelay> camera_relay;
  if (config.with_camera) {
    if (config.remote_scanner == "local") {
      logger->warn("\"camera\" is on, but the camera is only forwarded from a "
                   "remote sensor server; running without it");
    } else {
      camera_relay =
          std::make_shared<mslam::CameraRelay>(config.remote_scanner, logger);
      camera_relay->startSampling();
    }
  }

  mslam::SlamServer slam_server(logger, {}, std::move(camera_relay));
  slam_server.start();

  // Create sensor readers.
  std::shared_ptr<msensor::ILidar> lidar_sensor;
  std::shared_ptr<msensor::IImu> imu_sensor;

  if (config.remote_scanner == "local") {
    auto sensor_config_path =
        slam_config_path.empty()
            ? std::filesystem::path("config/publisher_config.json")
            : slam_config_path.parent_path() / "publisher_config.json";
    if (!std::filesystem::exists(sensor_config_path)) {
      sensor_config_path = msensor::Config::defaultConfigPath();
    }
    auto sensor_config = msensor::Config::fromFile(sensor_config_path);
    if (!sensor_config.mid360.enable) {
      throw std::runtime_error(
          "Local mode requires mid360.enable in the msensor publisher config");
    }
    if (sensor_config.mid360.config.empty()) {
      throw std::runtime_error(
          "Local mode requires mid360.config in the msensor publisher config");
    }

    std::filesystem::path mid360_config_path(sensor_config.mid360.config);
    if (mid360_config_path.is_relative()) {
      mid360_config_path =
          sensor_config_path.parent_path() / mid360_config_path;
    }
    if (!std::filesystem::exists(mid360_config_path)) {
      throw std::runtime_error("Mid360 config file does not exist: " +
                               mid360_config_path.string());
    }

    auto mid360 = std::make_shared<msensor::Mid360>(
        mid360_config_path.string(),
        sensor_config.mid360.accumulate_scan_count);
    mid360->init();
    mid360->setMode(msensor::Mid360::Mode::Normal);
    mid360->setScanPattern(msensor::Mid360::ScanPattern::NonRepetitive);
    mid360->startSampling();
    lidar_sensor = mid360;
    imu_sensor = mid360;
    slam_server.setSensorStatus(std::make_shared<LocalSensorStatus>());
    logger->info("Initialized local Mid360 using config: {}",
                 mid360_config_path.string());

  } else {
    auto remote = std::make_shared<msensor::SensorsRemoteClient>(
        config.remote_scanner,
        msensor::RemoteClientOptions{.scan_queue_size = k_remote_scan_queue,
                                     .imu_queue_size = k_remote_imu_queue});
    remote->init();
    remote->start();
    lidar_sensor = remote;
    imu_sensor = remote;
    slam_server.setSensorStatus(std::make_shared<RemoteSensorStatus>(remote));
    // start() only launches the reader threads (gRPC connects lazily and keeps
    // retrying), so whether the link is up is what GetStatus reports.
    logger->info("Connecting to remote sensor server at {}",
                 config.remote_scanner);
  }

  mslam::Slam slam(logger, config, map);
  mslam::SlamPipeline pipeline(slam, config, logger, slam_server,
                               loaded_map
                                   ? std::optional<mslam::LocalizationStart>(
                                         std::move(loaded_map->start))
                                   : std::nullopt);
  mslam::SlamRunner runner(pipeline, lidar_sensor, imu_sensor, config, logger);
  slam_server.setControl(&runner);

  std::signal(SIGINT, onTerminationSignal);
  std::signal(SIGTERM, onTerminationSignal);

  runner.run(g_stop_requested);
  // The confidence over every registered scan of the run (the pipeline also
  // logged a summary every ConfidenceMonitor::kWindowScans scans).
  logger->info(
      "Confidence, whole run: {}",
      mslam::formatConfidenceSummary(pipeline.confidenceMonitor().summary()));

  int exit_code = 0;
  if (tum_file.is_open() || !save_map_path.empty()) {
    // The run is over and this thread is the SLAM thread. A second Ctrl-C must
    // kill the process if the final optimization takes long.
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
    bool finished = false;
    try {
      pipeline.finish(); // pose graph: the open keyframe joins, loops close
      finished = true;
    } catch (const std::exception &error) {
      logger->error("Cannot finish the run: {}", error.what());
      exit_code = 1;
    }
    if (finished && tum_file.is_open()) {
      try {
        const auto result = pipeline.backendResult();
        const auto rows =
            mslam::resolveTrajectory(pipeline.scanRecords(), result.get());
        mslam::writeTumTrajectory(
            tum_file,
            mslam::describeTumExport(config, slam_config_path.string(),
                                     pipeline),
            rows);
        tum_file.close();
        if (!tum_file) {
          throw std::runtime_error("write failed");
        }
        logger->info("Wrote the trajectory to {}: {} rows", tum_path.string(),
                     rows.size());
      } catch (const std::exception &error) {
        logger->error("Cannot write the trajectory to {}: {}",
                      tum_path.string(), error.what());
        exit_code = 1;
      }
    }
    if (finished && !save_map_path.empty()) {
      try {
        const mslam::PointCloud map_cloud = slam_server.accumulatedMap();
        // The sensor source stands in for the recording of bench_slam.
        const auto bytes = mslam::writePlyPointCloud(
            save_map_path, map_cloud,
            mslam::mapProvenanceComments(config, config.remote_scanner,
                                         slam_config_path.string()));
        logger->info("Wrote the map to {}: {} points, {} bytes",
                     save_map_path.string(), map_cloud.size(),
                     static_cast<std::uintmax_t>(bytes));
      } catch (const std::exception &error) {
        logger->error("Cannot write the map to {}: {}", save_map_path.string(),
                      error.what());
        exit_code = 1;
      }
    }
  }

  // The runner is about to be destroyed: detach it from the server.
  slam_server.setControl(nullptr);
  slam_server.setSensorStatus(nullptr);
  return exit_code;
}

int main(int argc, char **argv) {
  // An error from the map loader, the pipeline or the sensors is reported like
  // the option errors, not as an abort.
  try {
    return runMslam(argc, argv);
  } catch (const std::exception &error) {
    std::cerr << "error: " << error.what() << "\n";
    return 1;
  }
}
