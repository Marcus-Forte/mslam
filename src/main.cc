#include "mslam/config/JsonConfig.hh"
#include <spdlog/logger.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include "msensor/config/config.hh"
#include "msensor/lidar/mid360.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CameraRelay.hh"
#include "mslam/slam/SensorStatus.hh"
#include "mslam/slam/SlamServer.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "mslam/slam/live/LiveRuns.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "remote_sensors.hh"
#include <atomic>
#include <csignal>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <getopt.h> // IWYU pragma: keep
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

// Queue depths requested from a remote sensor server (msensor's
// `max_queued_samples`). The IMU depth matches SensorInput's own IMU buffer, so
// the server never drops what mslam would keep. SensorInput keeps only the
// newest scan, so a deeper scan queue would be discarded on arrival.
constexpr uint32_t k_remote_imu_queue = 1000;
constexpr uint32_t k_remote_scan_queue = 5;

// Camera frames held for the loop of a run that is saved: seconds of a 10 Hz
// camera, far more than a scan takes.
constexpr std::size_t k_run_camera_queue = 64;

// Sensor link reported by the GetStatus RPC for a remote sensor server.
class RemoteSensorStatus final : public mslam::ISensorStatus {
public:
  RemoteSensorStatus(msensor::ServerConnection server,
                     std::shared_ptr<const msensor::RemoteLidar> lidar,
                     std::shared_ptr<const msensor::RemoteImu> imu)
      : server_(std::move(server)), lidar_(std::move(lidar)),
        imu_(std::move(imu)) {}

  mslam::SensorStatus sensorStatus() const override {
    const auto scan_age = lidar_->lastSampleAge();
    const auto imu_age = imu_->lastSampleAge();
    return {.link =
                mslam::classifySensorLink(server_.linkUp(), scan_age, imu_age),
            .address = server_.address(),
            .scan_age = scan_age,
            .imu_age = imu_age};
  }

private:
  msensor::ServerConnection server_;
  std::shared_ptr<const msensor::RemoteLidar> lidar_;
  std::shared_ptr<const msensor::RemoteImu> imu_;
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

// The first signal ends the program cleanly, saving a run going on; a second
// one ends it at once, also during a long save.
void onTerminationSignal(int signal_number) {
  g_stop_requested.store(true);
  std::signal(signal_number, SIG_DFL);
}

void printUsage(const char *program_name) {
  std::cout
      << "Usage: " << program_name
      << " [-c config.json] [--mode mapping|localization] [--map map.ply]"
         " [--initial-pose x,y,z,heading] [--save-run folder] [-h]\n"
      << "Waits for Start (a viewer's) and saves each run at Stop into "
         "\"runs_folder\".\n"
      << "  -c, --config <file>      Load SLAM configuration from JSON\n"
      << "      --mode <mode>        Start mode, overrides slam.mode: "
         "mapping or localization\n"
      << "      --map <file.ply>     Map to localize in (the frame of the "
         "session that made it), or a saved run folder (its map.ply); "
         "overrides localization.map and implies --mode localization. A "
         "relative path is relative to the working directory\n"
      << "      --initial-pose <x,y,z,heading>\n"
         "                           Where the sensor starts in the map's "
         "frame (m, rad); overrides localization.initial_pose. Needs a "
         "localization start\n"
      << "      --save-run <folder>  Start a run at once, with the raw sensor "
         "data, and save it into this new folder at SIGINT/SIGTERM. Needs -c\n"
      << "  -h, --help               Show this help message\n";
}

// What main() needs from the command line: the options override the config
// file, so they are applied after -c is loaded, whatever their order.
struct Options {
  std::filesystem::path config_path;
  std::filesystem::path save_run_path;
  mslam::LocalizationOverrides localization;
};

enum LongOnly { kMode = 256, kMap, kInitialPose, kSaveRun };

// Fills `options`; a value returned is the exit code with which the program
// ends here (--help, or an error already reported).
std::optional<int> parseCommandLine(int argc, char **argv, Options &options) {
  static const option long_options[] = {
      {"config", required_argument, nullptr, 'c'},
      {"mode", required_argument, nullptr, kMode},
      {"map", required_argument, nullptr, kMap},
      {"initial-pose", required_argument, nullptr, kInitialPose},
      {"save-run", required_argument, nullptr, kSaveRun},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};

  int opt;
  while ((opt = getopt_long(argc, argv, "c:h", long_options, nullptr)) != -1) {
    switch (opt) {
    case 'c':
      options.config_path = optarg;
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
    case kSaveRun:
      if (*optarg == '\0') {
        std::cerr << "error: --save-run needs the name of a folder\n";
        return 1;
      }
      options.save_run_path = optarg;
      break;

    case 'h':
      printUsage(argv[0]);
      return 0;

    case '?':
      printUsage(argv[0]);
      return 1;
    }
  }
  return std::nullopt;
}

struct LoadedConfiguration {
  mslam::SlamConfiguration config;
  /// Empty path and text without -c.
  mslam::ConfigSource source;
};

// The config file (the defaults without -c) with the command line's
// localization options on top, and where it came from, from one read of the
// file. Errors are thrown, as in the steps below: main() reports them.
LoadedConfiguration loadConfiguration(const Options &options) {
  LoadedConfiguration loaded;
  if (!options.config_path.empty()) {
    std::cout << "Using config: " << options.config_path.string() << std::endl;
    loaded.source.path = options.config_path.string();
    loaded.source.text = mslam::readConfigText(options.config_path);
    loaded.config = mslam::parseConfig(loaded.source.text,
                                       options.config_path.parent_path());
  }
  loaded.source.overrides =
      mslam::applyLocalizationOverrides(loaded.config, options.localization);
  return loaded;
}

std::shared_ptr<spdlog::logger> makeLogger(spdlog::level::level_enum level) {
  auto logger = std::make_shared<spdlog::logger>(
      "mslam", std::make_shared<spdlog::sinks::stdout_color_sink_mt>());
  logger->set_level(level);
  return logger;
}

// Refuses what a run folder cannot hold; `asker` is what wants one.
void checkRunCanBeSaved(const std::string &asker,
                        const LoadedConfiguration &loaded) {
  if (const auto refusal = mslam::tumExportRefusal(loaded.config)) {
    throw std::runtime_error(asker + ": " + *refusal);
  }
  mslam::checkConfigSource(loaded.config, loaded.source);
}

// What a saved run says of its sensors.
mslam::RunSource liveRunSource(const mslam::SlamConfiguration &config) {
  return {.live = true, .name = config.remote_scanner, .hash = {}};
}

// --save-run: refuses what a run folder cannot hold before any output file is
// opened, then creates the folder (removed again if nothing is saved into it).
// Null without the option.
std::unique_ptr<mslam::RunWriter>
openRunFolder(const Options &options, const LoadedConfiguration &loaded) {
  if (options.save_run_path.empty()) {
    return nullptr;
  }
  if (options.config_path.empty()) {
    throw std::runtime_error("--save-run needs -c <config>: the run folder "
                             "keeps a copy of the file");
  }
  checkRunCanBeSaved("--save-run", loaded);
  return std::make_unique<mslam::RunWriter>(options.save_run_path);
}

// The camera relay has its own connection and thread: the server forwards its
// frames to whoever watches, and the loop of a run that is saved polls a
// subscription of its own for them. No frame touches a pose. Null when off.
std::shared_ptr<mslam::CameraRelay>
startCameraRelay(const mslam::SlamConfiguration &config,
                 const std::shared_ptr<spdlog::logger> &logger) {
  if (!config.with_camera) {
    return nullptr;
  }
  if (config.remote_scanner == "local") {
    logger->warn("\"camera\" is on, but the camera is only forwarded from a "
                 "remote sensor server; running without it");
    return nullptr;
  }
  auto relay =
      std::make_shared<mslam::CameraRelay>(config.remote_scanner, logger);
  relay->startSampling();
  return relay;
}

// The sampling sensors and what GetStatus reports of them.
struct Sensors {
  std::shared_ptr<msensor::ILidar> lidar;
  std::shared_ptr<msensor::IImu> imu;
  std::shared_ptr<const mslam::ISensorStatus> status;
};

// The on-board Mid360, set up by the msensor config next to the SLAM
// config, or msensor's default one.
Sensors startLocalMid360(const std::filesystem::path &slam_config_path,
                         spdlog::logger &logger) {
  auto sensor_config_path =
      slam_config_path.empty()
          ? std::filesystem::path("config/msensor_config.json")
          : slam_config_path.parent_path() / "msensor_config.json";
  if (!std::filesystem::exists(sensor_config_path)) {
    sensor_config_path = msensor::Config::defaultConfigPath();
  }
  auto sensor_config = msensor::Config::fromFile(sensor_config_path);
  if (!sensor_config.mid360.enable) {
    throw std::runtime_error(
        "Local mode requires mid360.enable in the msensor config");
  }
  if (sensor_config.mid360.config.empty()) {
    throw std::runtime_error(
        "Local mode requires mid360.config in the msensor config");
  }

  std::filesystem::path mid360_config_path(sensor_config.mid360.config);
  if (mid360_config_path.is_relative()) {
    mid360_config_path = sensor_config_path.parent_path() / mid360_config_path;
  }
  if (!std::filesystem::exists(mid360_config_path)) {
    throw std::runtime_error("Mid360 config file does not exist: " +
                             mid360_config_path.string());
  }

  auto mid360 = std::make_shared<msensor::Mid360>(
      mid360_config_path.string(), sensor_config.mid360.accumulate_scan_count);
  mid360->init();
  mid360->setMode(msensor::Mid360::Mode::Normal);
  mid360->setScanPattern(msensor::Mid360::ScanPattern::NonRepetitive);
  mid360->startSampling();
  logger.info("Initialized local Mid360 using config: {}",
              mid360_config_path.string());
  return {mid360, mid360, std::make_shared<LocalSensorStatus>()};
}

Sensors connectRemoteSensors(const std::string &address,
                             spdlog::logger &logger) {
  const msensor::ServerConnection server(address);
  auto lidar =
      std::make_shared<msensor::RemoteLidar>(server, k_remote_scan_queue);
  auto imu = std::make_shared<msensor::RemoteImu>(server, k_remote_imu_queue);
  lidar->startSampling();
  imu->startSampling();
  // startSampling() only launches the reader thread (gRPC connects lazily and
  // keeps retrying), so whether the link is up is what GetStatus reports.
  logger.info("Connecting to remote sensor server at {}", address);
  return {lidar, imu, std::make_shared<RemoteSensorStatus>(server, lidar, imu)};
}

Sensors startSensors(const mslam::SlamConfiguration &config,
                     const std::filesystem::path &slam_config_path,
                     spdlog::logger &logger) {
  return config.remote_scanner == "local"
             ? startLocalMid360(slam_config_path, logger)
             : connectRemoteSensors(config.remote_scanner, logger);
}

} // namespace

// The order of the declarations is the order of construction, and in reverse
// of destruction: the runs go before the sensors, and those before the server
// they publish to.
static int runMslam(int argc, char **argv) {
  Options options;
  if (const auto exit_code = parseCommandLine(argc, argv, options)) {
    return *exit_code;
  }
  const LoadedConfiguration loaded = loadConfiguration(options);
  const mslam::SlamConfiguration &config = loaded.config;
  const auto logger = makeLogger(config.log_level);
  std::unique_ptr<mslam::RunWriter> run_writer = openRunFolder(options, loaded);
  if (!config.runs_folder.empty()) {
    checkRunCanBeSaved("runs_folder", loaded);
  }
  std::cout << config << std::endl;

  mslam::SlamServer slam_server(logger, {}, startCameraRelay(config, logger));
  Sensors sensors = startSensors(config, options.config_path, *logger);
  slam_server.setSensorStatus(std::move(sensors.status));

  mslam::LiveRunsOptions runs_options;
  runs_options.camera = [&slam_server] {
    return std::shared_ptr<msensor::Subscription<msensor::CameraFrame>>(
        slam_server.subscribeCamera(k_run_camera_queue));
  };
  mslam::LiveRuns runs(config, loaded.source, liveRunSource(config),
                       sensors.lidar, sensors.imu, slam_server, logger,
                       std::move(runs_options));
  if (run_writer) {
    runs.startRunIn(std::move(run_writer));
  }
  // The handlers act on `runs`: they end with the server, before it goes.
  struct StopServer {
    mslam::SlamServer &server;
    ~StopServer() { server.stop(); }
  } const stop_server{slam_server};
  slam_server.setControl(&runs);
  // After the control: the status always has the run.
  slam_server.start();

  std::signal(SIGINT, onTerminationSignal);
  std::signal(SIGTERM, onTerminationSignal);

  return runs.run(g_stop_requested) ? 0 : 1;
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
