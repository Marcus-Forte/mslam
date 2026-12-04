// Replays a recording through SlamPipeline the way test/bench_slam.cc replays a
// .pbscan: a flat recording (FlatRecording.hh) or a chunk manifest
// (manifest.json of wasm/pbscan_to_chunks.cc). Built natively as replay_flat,
// and for node as mslam_replay (wasm/CMakeLists.txt).
//
//   replay config.jsonc recording.flat|manifest.json [repeats]
//
// Prints the final pose (9 digits), like bench_slam. Single-threaded:
// slam.num_threads must be 1.

#include "ChunkFormat.hh"
#include "Replayer.hh"

#include "mslam/config/JsonConfig.hh"

#include <spdlog/spdlog.h>

#include <jsoncpp/json/json.h>

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;

double toMs(std::chrono::nanoseconds duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}

bool endsWith(const std::string &text, const std::string &suffix) {
  return text.size() >= suffix.size() &&
         text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

/// Reads one recording, record by record, from a flat file or from the chunks
/// of a manifest.
class RecordSource {
public:
  explicit RecordSource(const fs::path &recording) {
    if (endsWith(recording.string(), ".json")) {
      loadManifest(recording);
    } else {
      file_.reset(std::fopen(recording.string().c_str(), "rb"));
      if (!file_) {
        throw std::runtime_error("cannot open " + recording.string());
      }
      flat_ = std::make_unique<mslam::flat::Reader>(file_.get());
    }
  }

  bool next(mslam::flat::Record &record) {
    if (flat_) {
      return flat_->next(record);
    }
    while (true) {
      if (chunk_ && chunk_->next(record)) {
        return true;
      }
      if (chunk_index_ == chunk_files_.size()) {
        return false;
      }
      chunk_ = std::make_unique<mslam::chunk::ChunkReader>(
          readBytes(chunk_files_[chunk_index_++]));
    }
  }

private:
  void loadManifest(const fs::path &manifest) {
    Json::Value root;
    std::ifstream input(manifest);
    if (!input || !Json::parseFromStream(Json::CharReaderBuilder(), input,
                                         &root, nullptr)) {
      throw std::runtime_error("cannot parse " + manifest.string());
    }
    for (const auto &entry : root["chunks"]) {
      chunk_files_.push_back(manifest.parent_path() / entry["file"].asString());
    }
  }

  static std::vector<std::uint8_t> readBytes(const fs::path &file) {
    std::ifstream input(file, std::ios::binary);
    if (!input) {
      throw std::runtime_error("cannot open " + file.string());
    }
    return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(input), {});
  }

  struct FileCloser {
    void operator()(std::FILE *file) const { std::fclose(file); }
  };
  std::unique_ptr<std::FILE, FileCloser> file_;
  std::unique_ptr<mslam::flat::Reader> flat_;
  std::vector<fs::path> chunk_files_;
  std::size_t chunk_index_ = 0;
  std::unique_ptr<mslam::chunk::ChunkReader> chunk_;
};

void replayOnce(const mslam::SlamConfiguration &config,
                const fs::path &recording,
                const std::shared_ptr<spdlog::logger> &logger, int run) {
  mslam::replay::Replayer replayer(config, logger);
  RecordSource source(recording);

  const auto wall_start = Clock::now();
  mslam::flat::Record record;
  std::size_t records = 0;
  while (source.next(record)) {
    ++records;
    replayer.push(std::move(record));
  }
  replayer.finish();
  const double total_ms =
      toMs(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() -
                                                                wall_start));

  double register_ms = 0.0;
  for (const auto &result : replayer.results()) {
    register_ms += result.slam_ms;
  }
  // Final poses after finish(): the published one is the map frame with pose
  // graph (equal to the odometry pose otherwise).
  const auto pose = replayer.publishedPose();
  const auto odom = replayer.odometryPose();
  std::printf("run %d records=%zu scans=%llu total=%.1f ms | slam=%.1f ms | "
              "pose=[%.9f %.9f %.9f "
              "%.9f %.9f %.9f]\n",
              run, records, static_cast<unsigned long long>(replayer.scans()),
              total_ms, register_ms, pose[0], pose[1], pose[2], pose[3],
              pose[4], pose[5]);
  std::printf("  odometry pose=[%.9f %.9f %.9f %.9f %.9f %.9f]\n", odom[0],
              odom[1], odom[2], odom[3], odom[4], odom[5]);
  const auto &stats = replayer.slam().registrationStats();
  std::printf("  registration: imu_path=%zu dead_reckoning=%zu lidar_only=%zu "
              "| first round "
              "(n=%zu) mean %.3f mm / %.3f mrad | preintegrated %.3f s\n",
              stats.imu_scans, stats.dead_reckoning_scans,
              stats.lidar_only_scans, stats.first_round_scans,
              stats.meanFirstRoundTranslationMm(),
              stats.meanFirstRoundRotationMrad(), stats.preintegrated_seconds);
}

} // namespace

int main(int argc, char **argv) {
  if (argc < 3 || argc > 4) {
    std::fprintf(
        stderr,
        "usage: %s config.jsonc recording.flat|manifest.json [repeats]\n",
        argv[0]);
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
      std::fprintf(
          stderr,
          "error: the replay is single-threaded (slam.num_threads 1)\n");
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
