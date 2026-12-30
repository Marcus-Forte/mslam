#include "mslam/config/JsonConfig.hh"
#include <spdlog/logger.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include "msensor/config/config.hh"
#include "msensor/lidar/mid360.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CameraRelay.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/SensorStatus.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/SlamRunner.hh"
#include "mslam/slam/SlamServer.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "mslam/slam/run/RequestedSaves.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunSaver.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "remote_sensors.hh"
#include <atomic>
#include <csignal>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <getopt.h> // IWYU pragma: keep
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace {

// Queue depths requested from a remote sensor server (msensor's
// `max_queued_samples`). The IMU depth matches SensorInput's own IMU buffer, so
// the server never drops what mslam would keep. SensorInput keeps only the
// newest scan, so a deeper scan queue would be discarded on arrival.
constexpr uint32_t k_remote_imu_queue = 1000;
constexpr uint32_t k_remote_scan_queue = 5;

// Camera frames held for the loop when the run can be saved: seconds of a 10 Hz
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

void onTerminationSignal(int /*signal_number*/) {
  g_stop_requested.store(true);
}

// From here on Ctrl-C ends the program at once.
void restoreDefaultSignalHandlers() {
  std::signal(SIGINT, SIG_DFL);
  std::signal(SIGTERM, SIG_DFL);
}

void printUsage(const char *program_name) {
  std::cout
      << "Usage: " << program_name
      << " [-c config.json] [-t trajectory.tum] [--mode mapping|localization]"
         " [--map map.ply] [--initial-pose x,y,z,heading]"
         " [--save-map map.ply] [--save-run folder] [-h]\n"
      << "  -c, --config <file>      Load SLAM configuration from JSON\n"
      << "  -t, --trajectory <file>  On exit (SIGINT/SIGTERM), write the "
         "loop-corrected trajectory in the TUM format\n"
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
      << "      --save-map <file.ply>\n"
         "                           On exit (SIGINT/SIGTERM), write the "
         "accumulated map, as GetMap serves it, as a binary PLY. Allowed in "
         "every mode; not the file --map reads\n"
      << "      --save-run <folder>  On exit (SIGINT/SIGTERM), save the run as "
         "one new folder: configuration, trajectory, map, keyframes and, with "
         "the camera on, their images. Needs -c\n"
      << "  -h, --help               Show this help message\n";
}

// What main() needs from the command line: the options override the config
// file, so they are applied after -c is loaded, whatever their order.
struct Options {
  std::filesystem::path config_path;
  std::filesystem::path tum_path;
  std::filesystem::path save_map_path;
  std::filesystem::path save_run_path;
  mslam::LocalizationOverrides localization;
};

enum LongOnly { kMode = 256, kMap, kInitialPose, kSaveMap, kSaveRun };

// Fills `options`; a value returned is the exit code with which the program
// ends here (--help, or an error already reported).
std::optional<int> parseCommandLine(int argc, char **argv, Options &options) {
  static const option long_options[] = {
      {"config", required_argument, nullptr, 'c'},
      {"trajectory", required_argument, nullptr, 't'},
      {"mode", required_argument, nullptr, kMode},
      {"map", required_argument, nullptr, kMap},
      {"initial-pose", required_argument, nullptr, kInitialPose},
      {"save-map", required_argument, nullptr, kSaveMap},
      {"save-run", required_argument, nullptr, kSaveRun},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};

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

// "runs_folder": the saves clients may ask for; null without it.
std::shared_ptr<mslam::RequestedSaves>
makeRequestedSaves(const LoadedConfiguration &loaded,
                   const std::shared_ptr<spdlog::logger> &logger) {
  if (loaded.config.runs_folder.empty()) {
    return nullptr;
  }
  checkRunCanBeSaved("runs_folder", loaded);
  auto saves = std::make_shared<mslam::RequestedSaves>(
      loaded.config, loaded.source, liveRunSource(loaded.config), logger);
  logger->info("Clients can save the run (SaveRun) into {}",
               std::filesystem::absolute(loaded.config.runs_folder).string());
  return saves;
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

// --save-map: writable now rather than after a long session. The probe does not
// truncate an existing file (a killed session must not destroy it) and removes
// what it created.
void checkSaveMapPath(const std::filesystem::path &path) {
  const bool existed = std::filesystem::exists(path);
  {
    std::ofstream probe(path, std::ios::binary | std::ios::app);
    if (!probe) {
      throw std::runtime_error("cannot open " + path.string() + " for writing");
    }
  }
  if (!existed) {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
  }
}

// The trajectory export: refuse a configuration that cannot give one, and
// fail on an unwritable path now rather than after a long session. Not open
// without -t.
std::ofstream openTrajectoryFile(const std::filesystem::path &path,
                                 const mslam::SlamConfiguration &config) {
  std::ofstream file;
  if (path.empty()) {
    return file;
  }
  if (const auto refusal = mslam::tumExportRefusal(config)) {
    throw std::runtime_error("-t: " + *refusal);
  }
  file.open(path, std::ios::trunc);
  if (!file) {
    std::ostringstream message;
    message << "cannot open " << path << " for writing"; // the path quoted
    throw std::runtime_error(message.str());
  }
  return file;
}

// The map the run starts with.
struct StartMap {
  std::shared_ptr<mslam::IMap> map; ///< what the Slam registers against
  /// A localization start: handed to the pipeline with the map.
  std::optional<mslam::LocalizationStart> localization;
};

// A localization start loads the map file (an unreadable map ends the program
// before the sensors and the server start) and tracks in its frozen fine map;
// mapping starts with an empty one.
StartMap makeStartMap(const mslam::SlamConfiguration &config,
                      spdlog::logger &logger) {
  StartMap start;
  if (config.mode == mslam::SlamMode::Localization) {
    auto loaded = mslam::loadLocalizationMap(config, logger);
    start.map = loaded.start.map.registrationMap();
    start.localization = std::move(loaded.start);
  } else {
    const auto voxel_map = std::make_shared<mslam::VoxelHashMap>(
        config.map_parameters.resolution,
        config.map_parameters.max_points_per_voxel);
    voxel_map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
    start.map = voxel_map;
  }
  return start;
}

// The camera relay has its own connection and thread: the server forwards its
// frames to whoever watches, and when the run can be saved (--save-run or
// "runs_folder") the loop polls a subscription of its own for the keyframes'
// images. No frame touches a pose. Null when off.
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

// -t: the loop-corrected trajectory of a finished run.
void writeTrajectory(std::ofstream &file, const Options &options,
                     const mslam::SlamConfiguration &config,
                     const mslam::SlamPipeline &pipeline,
                     spdlog::logger &logger) {
  const auto result = pipeline.backendResult();
  const auto rows =
      mslam::resolveTrajectory(pipeline.scanRecords(), result.get());
  mslam::writeTrajectoryFile(
      file, options.tum_path.string(),
      mslam::describeTumExport(config, options.config_path.string(), pipeline),
      rows);
  logger.info("Wrote the trajectory to {}: {} rows", options.tum_path.string(),
              rows.size());
}

// --save-map: the accumulated map, as GetMap serves it.
void writeMap(const Options &options, const mslam::SlamConfiguration &config,
              const mslam::SlamPipeline &pipeline, mslam::PointCloud map_cloud,
              spdlog::logger &logger) {
  const std::string path = options.save_map_path.string();
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  if (!file) {
    throw std::runtime_error("cannot open " + path + " for writing");
  }
  const auto map =
      std::make_shared<const mslam::PointCloud>(std::move(map_cloud));
  const auto start = mslam::startConfiguration(config, pipeline);
  // The sensor source stands in for the recording of bench_slam.
  const auto bytes = mslam::writeMapFile(
      file, path, {&map, 1}, start.map_parameters,
      mslam::mapProvenanceComments(start, config.remote_scanner,
                                   options.config_path.string()));
  logger.info("Wrote the map to {}: {} points, {} bytes", path, map->size(),
              bytes);
}

// --save-run: the whole run as one folder, as a save during the run is made.
// False if it failed, which is logged.
bool saveRun(std::unique_ptr<mslam::RunWriter> writer,
             const LoadedConfiguration &loaded,
             const mslam::SlamPipeline &pipeline,
             const std::shared_ptr<spdlog::logger> &logger) {
  mslam::RunSaver saver(loaded.config, loaded.source,
                        liveRunSource(loaded.config), logger);
  saver.request(std::move(writer));
  saver.poll(pipeline); // taken: after finish() the back end is never behind
  return saver.wait().value().error.empty();
}

// What -t, --save-map and --save-run ask for, and a client's save under way,
// once the run is over and this thread is the SLAM thread. Returns the exit
// code; a failed output does not stop the others.
int writeRunOutputs(std::ofstream &tum_file,
                    std::unique_ptr<mslam::RunWriter> run_writer,
                    const Options &options, const LoadedConfiguration &loaded,
                    mslam::SlamPipeline &pipeline,
                    const mslam::SlamServer &server,
                    mslam::RequestedSaves *saves,
                    const std::shared_ptr<spdlog::logger> &log) {
  spdlog::logger &logger = *log;
  const bool client_save =
      saves != nullptr && saves->saveStatus().state == mslam::SaveState::Saving;
  if (!tum_file.is_open() && options.save_map_path.empty() && !run_writer &&
      !client_save) {
    return 0;
  }
  // A second Ctrl-C must kill the process if the final optimization takes long.
  restoreDefaultSignalHandlers();
  try {
    pipeline.finish(); // pose graph: the open keyframe joins, loops close
  } catch (const std::exception &error) {
    logger.error("Cannot finish the run: {}", error.what());
    return 1;
  }

  int exit_code = 0;
  if (client_save) {
    saves->saver().poll(pipeline); // taken now if it was still waiting
  }
  if (tum_file.is_open()) {
    try {
      writeTrajectory(tum_file, options, loaded.config, pipeline, logger);
    } catch (const std::exception &error) {
      logger.error("Cannot write the trajectory to {}: {}",
                   options.tum_path.string(), error.what());
      exit_code = 1;
    }
  }
  if (!options.save_map_path.empty()) {
    try {
      writeMap(options, loaded.config, pipeline, server.accumulatedMap(),
               logger);
    } catch (const std::exception &error) {
      logger.error("Cannot write the map to {}: {}",
                   options.save_map_path.string(), error.what());
      exit_code = 1;
    }
  }
  if (run_writer) {
    try {
      if (!saveRun(std::move(run_writer), loaded, pipeline, log)) {
        exit_code = 1;
      }
    } catch (const std::exception &error) {
      logger.error("Cannot save the run to {}: {}",
                   options.save_run_path.string(), error.what());
      exit_code = 1;
    }
  }
  // Last: a client's save does not delay what the command line asked for.
  if (client_save && !saves->saver().wait().value().error.empty()) {
    exit_code = 1;
  }
  return exit_code;
}

} // namespace

// The order of the declarations is the order of construction, and in reverse
// of destruction: the runner and the pipeline go before the sensors, and those
// before the server the pipeline publishes to.
static int runMslam(int argc, char **argv) {
  Options options;
  if (const auto exit_code = parseCommandLine(argc, argv, options)) {
    return *exit_code;
  }
  const LoadedConfiguration loaded = loadConfiguration(options);
  const mslam::SlamConfiguration &config = loaded.config;
  for (const auto &file : {options.tum_path, options.save_map_path}) {
    if (!file.empty()) {
      mslam::refuseToOverwriteRunFile(file);
    }
  }
  if (!options.save_map_path.empty()) {
    mslam::refuseToOverwriteLoadedMap(options.save_map_path, config);
  }
  const auto logger = makeLogger(config.log_level);
  std::unique_ptr<mslam::RunWriter> run_writer = openRunFolder(options, loaded);
  const std::shared_ptr<mslam::RequestedSaves> saves =
      makeRequestedSaves(loaded, logger);
  if (!options.save_map_path.empty()) {
    checkSaveMapPath(options.save_map_path);
  }
  std::cout << config << std::endl;
  std::ofstream tum_file = openTrajectoryFile(options.tum_path, config);

  StartMap start = makeStartMap(config, *logger);

  mslam::SlamServer slam_server(logger, {}, startCameraRelay(config, logger));
  // Before the start, so that the status always tells what the configuration
  // does; requests are refused until the loop is about to run.
  slam_server.setRunSaving(saves);
  slam_server.start();

  Sensors sensors = startSensors(config, options.config_path, *logger);
  slam_server.setSensorStatus(std::move(sensors.status));

  mslam::Slam slam(logger, config, start.map);
  mslam::SlamPipeline pipeline(slam, config, logger, slam_server,
                               std::move(start.localization));
  // Only a saved run has a use for the frames.
  std::shared_ptr<msensor::Subscription<msensor::CameraFrame>> camera;
  if (run_writer || saves) {
    camera = slam_server.subscribeCamera(k_run_camera_queue);
  }
  if (camera && !config.camera_calibration) {
    logger->warn("the configuration has no \"camera_calibration\": a saved run "
                 "keeps its images, but nothing can place them in the map");
  }
  mslam::SlamRunnerOptions runner_options;
  runner_options.camera = camera;
  if (saves) {
    runner_options.save_point =
        [&saver = saves->saver()](const mslam::SlamPipeline &run) {
          return saver.poll(run);
        };
  }
  mslam::SlamRunner runner(pipeline, sensors.lidar, sensors.imu, config, logger,
                           std::move(runner_options));
  slam_server.setControl(&runner);

  std::signal(SIGINT, onTerminationSignal);
  std::signal(SIGTERM, onTerminationSignal);

  if (saves) {
    saves->open();
  }
  runner.run(g_stop_requested);
  // Now: while the back end finishes, the camera goes on filling the queue with
  // frames that are not part of the run.
  const std::size_t lost_frames = camera ? camera->dropped() : 0;
  if (saves) {
    // close() waits for a request that is making its folder, on a mount that
    // may be dead: Ctrl-C must end that.
    restoreDefaultSignalHandlers();
    saves->close(); // no new save from here on
  }
  if (lost_frames > 0) {
    logger->warn("{} camera frames were lost because the loop was busy; a "
                 "keyframe can lack its image for that reason",
                 lost_frames);
  }
  logger->info("Trust, whole run: {}", pipeline.trustMonitor().summary());

  const int exit_code =
      writeRunOutputs(tum_file, std::move(run_writer), options, loaded,
                      pipeline, slam_server, saves.get(), logger);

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
