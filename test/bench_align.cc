// Offline driver of the localization start's InitialAligner
// (docs/localization_history.md, Step 4b): aligns the first scans of a
// recording against a saved map, from a hint, and prints what the aligner
// found.
//
//   bench_align -c <mslam config> --map <map.ply> [--first-scans N]
//               [--hint x,y,z,heading] [--position-sigma m]
//               [--heading-sigma rad] [--truth x,y,z,heading]
//               [--threads n] [--repeats n] [--log-level level]
//               [--set key=value]... [--fine-radius n]
//               [--grid --label name [--reference x,y,z,rx,ry,rz] ...]
//               <recording.pbscan>
//
// Defaults come from the config: the hint and the two sigmas from
// `localization.initial_pose`, `initial_position_sigma` and
// `initial_heading_sigma`, N from `localization.init_scans`, the threads from
// `slam.num_threads`, and every init_* setting of the aligner from the
// `localization` block (the block is read whatever `slam.mode` is).
//
// The map is the PLY of --map (its provenance comments are checked against the
// config, as a localization start will), built with
// LocalizationMap::forStartup: the fine map from the config's `map.*` keys, and
// the coarse map from `localization.init_coarse_*`.
//
// The window is readPbscanFirstScans(): the raw points of the first N scans
// without the (0,0,0) misses and closer than `min_distance_to_center`, not
// deskewed and not thinned or intensity filtered (the aligner thins it). That
// is the cloud Step 0a measured. The localization start of the pipeline (Step
// 4d) will pass the scans after Preprocessor::process instead, so its window
// is smaller (voxel and intensity filters) and its numbers will differ.
//
// The specific force is the mean accelerometer reading of the recording's IMU
// samples whose timestamp lies from the first window scan's stamp to its last
// point's time (the last window scan's stamp plus (points - 1) /
// points_per_second), times `imu_acceleration_scale`; only its direction is
// used. The file is read in order up to the first sample after that time.
//
// --truth names the pose the result should have: the output then also shows
// the error of the result against it and the rank of the candidate nearest to
// it among the candidates ordered by score (1 = refined first).
//
// Step 0b measurement options (docs/localization_history.md):
//   --set init_xxx=value   overrides one `localization.init_*` setting of the
//                          config (repeatable; any numeric init_* key)
//   --loss huber|cauchy --loss-scale m   a robust loss (scale in metres) on
//                          both ICP stages of the aligner (off by default)
//   --preprocess           the window as the pipeline will hand it over: each
//                          scan through the config's voxel filter (range,
//                          voxel_size, min_intensity) instead of the raw points
//   --fine-radius n        builds the fine map with this search radius instead
//                          of `map.search_radius`
//   --grid                 instead of one alignment, aligns from a grid of
//   hints
//                          around --center (x,y,z,heading; default the hint)
//                          and prints one `GRID,...` CSV line per run (the
//                          header is `GRID,label,...`; every other line is a
//                          comment for the CSV). The hints are the center plus
//                          a position error (--grid-positions m,..., in the
//                          --grid-directions deg,...; 0 m is one hint) crossed
//                          with a heading error (--grid-headings deg,...), all
//                          with the sigmas of --position-sigma and
//                          --heading-sigma. --reference x,y,z,rx,ry,rz (mslam's
//                          Euler angles) is the pose a result is compared with
//                          (error columns; none without). --label names the
//                          pair in the rows.
//
// With --repeats n the alignment runs n times in the same process (the
// aligner keeps its registrations between calls), the minimum times are
// printed, and the exit status is 1 if any repeat's result differs from the
// first in anything but the times. Not registered with CTest.
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/localization/InitialAligner.hh"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

int usage(const char *program) {
  std::fprintf(
      stderr,
      "usage: %s -c config.jsonc --map map.ply [--first-scans n] "
      "[--hint x,y,z,heading] [--position-sigma m] [--heading-sigma rad] "
      "[--truth x,y,z,heading] [--threads n] [--repeats n] "
      "[--log-level level] [--set key=value]... [--fine-radius n] "
      "[--loss huber|cauchy --loss-scale m] [--preprocess] "
      "[--grid --label name [--reference x,y,z,rx,ry,rz] "
      "[--center x,y,z,heading] [--grid-positions m,..] "
      "[--grid-directions deg,..] [--grid-headings deg,..]] "
      "recording.pbscan\n"
      "  Aligns the first scans of the recording against the map from a hint "
      "(InitialAligner) and prints the result.\n"
      "  The hint, the sigmas, the number of scans and the threads default to "
      "localization.* and slam.num_threads of the config.\n",
      program);
  return 1;
}

bool parseUnsigned(std::string_view text, unsigned &value) {
  const auto [end, error] =
      std::from_chars(text.data(), text.data() + text.size(), value);
  return error == std::errc{} && end == text.data() + text.size();
}

bool parseDouble(std::string_view text, double &value) {
  const auto [end, error] =
      std::from_chars(text.data(), text.data() + text.size(), value);
  return error == std::errc{} && end == text.data() + text.size() &&
         std::isfinite(value);
}

double wrapAngle(double angle) {
  return std::remainder(angle, 2.0 * std::numbers::pi);
}

double degrees(double radians) { return radians * 180.0 / std::numbers::pi; }

struct SpecificForce {
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  std::size_t samples = 0;
};

// Mean accelerometer reading over the window's time span (see the header).
SpecificForce meanSpecificForce(const std::string &recording,
                                std::size_t num_scans,
                                unsigned points_per_second, double scale) {
  msensor::ScanPlayer player{recording};
  std::vector<msensor::IMUData> samples;
  std::size_t scans = 0;
  std::optional<std::uint64_t> first_stamp;
  std::optional<std::uint64_t> end_stamp;
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kScan) {
      if (scans < num_scans) {
        const auto scan = msensor::fromProtobuf(entry.scan());
        if (!first_stamp) {
          first_stamp = scan.header.timestamp;
        }
        end_stamp = mslam::ImuScanSynchronizer::scanEndTimestamp(
                        scan, points_per_second)
                        .value_or(scan.header.timestamp);
        ++scans;
      }
    } else if (entry.entry_case() == sensors::RecordingEntry::kImu) {
      const auto imu = msensor::fromProtobuf(entry.imu());
      samples.push_back(imu);
      if (end_stamp && scans >= num_scans &&
          imu.header.timestamp > *end_stamp) {
        break;
      }
    }
  }
  SpecificForce force;
  if (!first_stamp || !end_stamp) {
    return force;
  }
  for (const auto &imu : samples) {
    if (imu.header.timestamp >= *first_stamp &&
        imu.header.timestamp <= *end_stamp) {
      force.mean += Eigen::Vector3d(imu.ax, imu.ay, imu.az);
      ++force.samples;
    }
  }
  if (force.samples > 0) {
    force.mean *= scale / static_cast<double>(force.samples);
  }
  return force;
}

// The window as the pipeline will hand it over (--preprocess): each of the
// first scans through the VoxelFilter of the config's preprocessor settings
// (min_distance_to_center, voxel_size, downsample_filter, min_intensity), no
// deskew (the start is still), concatenated in scan order.
mslam::PointCloud
readPreprocessedFirstScans(const std::string &recording, std::size_t num_scans,
                           const mslam::PreProcessor &settings) {
  msensor::ScanPlayer player{recording};
  mslam::VoxelFilter filter;
  mslam::PointCloud window;
  mslam::PointCloud filtered;
  std::size_t scans = 0;
  while (scans < num_scans && player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() != sensors::RecordingEntry::kScan) {
      continue;
    }
    const auto scan = msensor::fromProtobuf(entry.scan());
    filter.apply(scan.points, settings.min_distance_to_center,
                 settings.voxel_size, settings.downsample_filter,
                 settings.min_intensity, filtered);
    window.insert(window.end(), filtered.begin(), filtered.end());
    ++scans;
  }
  return window;
}

// Everything a repeat must reproduce bit for bit (the times excepted).
bool sameResult(const mslam::InitialAlignment &a,
                const mslam::InitialAlignment &b) {
  const auto same_fit = [](const mslam::RegistrationFit &x,
                           const mslam::RegistrationFit &y) {
    return x.valid == y.valid && x.matched == y.matched &&
           x.points == y.points && x.rms_m == y.rms_m;
  };
  const auto same_pose = [](const Eigen::Affine3d &x,
                            const Eigen::Affine3d &y) {
    return x.matrix() == y.matrix();
  };
  if (a.reason != b.reason || a.has_pose != b.has_pose ||
      !same_pose(a.pose, b.pose) || !same_fit(a.fit, b.fit) ||
      a.runner_up.has_value() != b.runner_up.has_value() ||
      a.uniqueness != b.uniqueness || a.eigenvalues != b.eigenvalues ||
      a.translation_information != b.translation_information ||
      a.rotation_information != b.rotation_information ||
      a.candidate_count != b.candidate_count ||
      a.coarse_refinements != b.coarse_refinements ||
      a.distinct_results != b.distinct_results ||
      a.candidates.size() != b.candidates.size() ||
      a.results.size() != b.results.size()) {
    return false;
  }
  if (a.runner_up && (!same_pose(a.runner_up->pose, b.runner_up->pose) ||
                      !same_fit(a.runner_up->fit, b.runner_up->fit))) {
    return false;
  }
  for (std::size_t i = 0; i < a.candidates.size(); ++i) {
    if (a.candidates[i].heading != b.candidates[i].heading ||
        a.candidates[i].offset != b.candidates[i].offset ||
        a.candidates[i].score != b.candidates[i].score ||
        a.candidates[i].refined != b.candidates[i].refined) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.results.size(); ++i) {
    if (a.results[i].candidate != b.results[i].candidate ||
        !same_pose(a.results[i].coarse_pose, b.results[i].coarse_pose) ||
        !same_pose(a.results[i].fine.pose, b.results[i].fine.pose) ||
        !same_fit(a.results[i].fine.fit, b.results[i].fine.fit) ||
        a.results[i].plausible != b.results[i].plausible) {
      return false;
    }
  }
  return true;
}

void printPose(const char *label, const Eigen::Affine3d &pose) {
  const mslam::SlamState state = mslam::toSlamState(pose);
  std::printf("%s %.9f %.9f %.9f %.9f %.9f %.9f", label, state.position.x(),
              state.position.y(), state.position.z(), state.rotation.x(),
              state.rotation.y(), state.rotation.z());
}

void printFit(const mslam::RegistrationFit &fit) {
  std::printf("matched=%zu/%zu (%.1f %%) rms=%.3f mm", fit.matched, fit.points,
              100.0 * fit.matchedFraction(), 1e3 * fit.rms_m);
}

// The numeric init_* settings --set can override.
bool setInitKey(mslam::LocalizationParameters &loc, const std::string &key,
                double value) {
  using D = double mslam::LocalizationParameters::*;
  using U = unsigned int mslam::LocalizationParameters::*;
  static const std::pair<const char *, D> doubles[] = {
      {"init_min_matched_fraction",
       &mslam::LocalizationParameters::init_min_matched_fraction},
      {"init_max_rms", &mslam::LocalizationParameters::init_max_rms},
      {"init_coarse_resolution",
       &mslam::LocalizationParameters::init_coarse_resolution},
      {"init_coarse_gate", &mslam::LocalizationParameters::init_coarse_gate},
      {"init_coarse_voxel", &mslam::LocalizationParameters::init_coarse_voxel},
      {"init_fine_gate", &mslam::LocalizationParameters::init_fine_gate},
      {"init_fine_voxel", &mslam::LocalizationParameters::init_fine_voxel},
      {"init_heading_step", &mslam::LocalizationParameters::init_heading_step},
      {"init_position_step",
       &mslam::LocalizationParameters::init_position_step},
      {"init_separation_distance",
       &mslam::LocalizationParameters::init_separation_distance},
      {"init_separation_angle",
       &mslam::LocalizationParameters::init_separation_angle},
      {"init_uniqueness_ratio",
       &mslam::LocalizationParameters::init_uniqueness_ratio},
      {"init_min_translation_information",
       &mslam::LocalizationParameters::init_min_translation_information},
      {"init_min_rotation_information",
       &mslam::LocalizationParameters::init_min_rotation_information},
  };
  static const std::pair<const char *, U> counts[] = {
      {"init_min_matches", &mslam::LocalizationParameters::init_min_matches},
      {"init_coarse_max_points_per_voxel",
       &mslam::LocalizationParameters::init_coarse_max_points_per_voxel},
      {"init_reg_iterations",
       &mslam::LocalizationParameters::init_reg_iterations},
      {"init_optimizer_iterations",
       &mslam::LocalizationParameters::init_optimizer_iterations},
      {"init_max_candidates",
       &mslam::LocalizationParameters::init_max_candidates},
      {"init_refine_candidates",
       &mslam::LocalizationParameters::init_refine_candidates},
      {"init_max_refinements",
       &mslam::LocalizationParameters::init_max_refinements},
  };
  for (const auto &[name, member] : doubles) {
    if (key == name) {
      loc.*member = value;
      return true;
    }
  }
  for (const auto &[name, member] : counts) {
    if (key == name && value >= 0.0) {
      loc.*member = static_cast<unsigned int>(value);
      return true;
    }
  }
  return false;
}

std::vector<double> parseList(std::string_view text) {
  std::vector<double> values;
  std::stringstream stream{std::string(text)};
  std::string item;
  while (std::getline(stream, item, ',')) {
    double value = 0.0;
    if (!parseDouble(item, value)) {
      return {};
    }
    values.push_back(value);
  }
  return values;
}

// The grid of hints of one pair (--grid): prints one CSV line per run.
int runGrid(mslam::InitialAligner &aligner, const mslam::LocalizationMap &map,
            const mslam::PointCloud &window, const Eigen::Vector3d &force,
            const mslam::InitialPose &center,
            const std::optional<std::vector<double>> &reference,
            const std::vector<double> &positions,
            const std::vector<double> &directions,
            const std::vector<double> &headings, double position_sigma,
            double heading_sigma, const std::string &label) {
  std::optional<Eigen::Affine3d> reference_pose;
  if (reference) {
    reference_pose =
        mslam::toAffine((*reference)[0], (*reference)[1], (*reference)[2],
                        (*reference)[3], (*reference)[4], (*reference)[5]);
  }
  std::printf("GRID,label,position_m,direction_deg,heading_deg,accepted,reason,"
              "position_error_m,rotation_error_deg,matched_fraction,matched,"
              "rms_m,uniqueness,translation_information,rotation_information,"
              "candidates,refinements,distinct,total_ms\n");
  for (const double position : positions) {
    const std::vector<double> dirs =
        position == 0.0 ? std::vector<double>{0.0} : directions;
    for (const double direction : dirs) {
      for (const double heading : headings) {
        mslam::AlignmentHint hint;
        const double rad = direction * std::numbers::pi / 180.0;
        hint.pose = {center.x + position * std::cos(rad),
                     center.y + position * std::sin(rad), center.z,
                     center.heading + heading * std::numbers::pi / 180.0};
        hint.position_sigma = position_sigma;
        hint.heading_sigma = heading_sigma;
        const mslam::InitialAlignment result =
            aligner.align(map.map(), map.coarseMap(), window, force, hint);
        std::string position_error = "", rotation_error = "";
        if (reference_pose && result.has_pose) {
          const Eigen::Matrix3d relative =
              reference_pose->linear().transpose() * result.pose.linear();
          char buffer[64];
          std::snprintf(
              buffer, sizeof buffer, "%.6f",
              (result.pose.translation() - reference_pose->translation())
                  .norm());
          position_error = buffer;
          std::snprintf(buffer, sizeof buffer, "%.4f",
                        degrees(Eigen::AngleAxisd(relative).angle()));
          rotation_error = buffer;
        }
        std::printf("GRID,%s,%g,%g,%g,%d,%s,%s,%s,%.5f,%zu,%.6f,%.4f,%.5f,"
                    "%.5f,%zu,%zu,%zu,%.1f\n",
                    label.c_str(), position, direction, heading,
                    result.accepted() ? 1 : 0,
                    std::string(toString(result.reason)).c_str(),
                    position_error.c_str(), rotation_error.c_str(),
                    result.fit.matchedFraction(), result.fit.matched,
                    result.fit.rms_m,
                    std::isinf(result.uniqueness) ? -1.0 : result.uniqueness,
                    result.translation_information, result.rotation_information,
                    result.candidate_count, result.coarse_refinements,
                    result.distinct_results, result.times.total_ms);
        std::fflush(stdout);
      }
    }
  }
  return 0;
}

int run(int argc, char **argv) {
  std::string config_path;
  std::string map_path;
  std::string recording;
  std::optional<unsigned> first_scans;
  std::optional<mslam::InitialPose> hint_override;
  std::optional<double> position_sigma;
  std::optional<double> heading_sigma;
  std::optional<mslam::InitialPose> truth;
  std::optional<unsigned> threads;
  unsigned repeats = 1;
  std::optional<spdlog::level::level_enum> log_level;
  std::vector<std::pair<std::string, double>> overrides;
  std::optional<int> fine_radius;
  std::string loss_name;
  double loss_scale = 0.05;
  bool preprocess = false;
  bool grid = false;
  std::string label = "pair";
  std::optional<std::vector<double>> reference;
  std::optional<mslam::InitialPose> center;
  std::vector<double> grid_positions{0.0, 0.25, 0.5, 1.0, 2.0};
  std::vector<double> grid_directions{0.0, 90.0, 180.0, 270.0};
  std::vector<double> grid_headings{0.0, 15.0, 30.0, 60.0, 90.0, 180.0};

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    const auto value = [&]() -> const char * {
      return i + 1 < argc ? argv[++i] : nullptr;
    };
    if (arg == "-c" || arg == "--config") {
      const char *v = value();
      if (v == nullptr) {
        return usage(argv[0]);
      }
      config_path = v;
    } else if (arg == "--map") {
      const char *v = value();
      if (v == nullptr) {
        return usage(argv[0]);
      }
      map_path = v;
    } else if (arg == "--first-scans" || arg == "--threads" ||
               arg == "--repeats") {
      const char *v = value();
      unsigned parsed = 0;
      if (v == nullptr || !parseUnsigned(v, parsed)) {
        std::fprintf(stderr, "error: invalid %s\n", std::string(arg).c_str());
        return usage(argv[0]);
      }
      if (arg == "--first-scans") {
        first_scans = parsed;
      } else if (arg == "--threads") {
        threads = parsed;
      } else {
        repeats = parsed;
      }
    } else if (arg == "--hint" || arg == "--truth") {
      const char *v = value();
      const auto pose = v ? mslam::parseInitialPose(v) : std::nullopt;
      if (!pose) {
        std::fprintf(stderr,
                     "error: invalid %s: expected four finite numbers "
                     "x,y,z,heading\n",
                     std::string(arg).c_str());
        return usage(argv[0]);
      }
      (arg == "--hint" ? hint_override : truth) = pose;
    } else if (arg == "--position-sigma" || arg == "--heading-sigma") {
      const char *v = value();
      double parsed = 0.0;
      if (v == nullptr || !parseDouble(v, parsed) || parsed < 0.0) {
        std::fprintf(stderr, "error: invalid %s: expected a number >= 0\n",
                     std::string(arg).c_str());
        return usage(argv[0]);
      }
      (arg == "--position-sigma" ? position_sigma : heading_sigma) = parsed;
    } else if (arg == "--set") {
      const char *v = value();
      const std::string text = v ? v : "";
      const auto eq = text.find('=');
      double parsed = 0.0;
      if (eq == std::string::npos ||
          !parseDouble(std::string_view(text).substr(eq + 1), parsed)) {
        std::fprintf(stderr, "error: --set expects key=number\n");
        return usage(argv[0]);
      }
      overrides.emplace_back(text.substr(0, eq), parsed);
    } else if (arg == "--loss" || arg == "--loss-scale") {
      const char *v = value();
      if (v == nullptr) {
        return usage(argv[0]);
      }
      if (arg == "--loss") {
        loss_name = v;
        if (loss_name != "huber" && loss_name != "cauchy" &&
            loss_name != "none") {
          std::fprintf(stderr, "error: --loss is huber, cauchy or none\n");
          return usage(argv[0]);
        }
      } else if (!parseDouble(v, loss_scale) || !(loss_scale > 0.0)) {
        std::fprintf(stderr, "error: invalid --loss-scale\n");
        return usage(argv[0]);
      }
    } else if (arg == "--fine-radius") {
      const char *v = value();
      unsigned parsed = 0;
      if (v == nullptr || !parseUnsigned(v, parsed) || parsed > 8) {
        std::fprintf(stderr, "error: --fine-radius expects 0 to 8\n");
        return usage(argv[0]);
      }
      fine_radius = static_cast<int>(parsed);
    } else if (arg == "--preprocess") {
      preprocess = true;
    } else if (arg == "--grid") {
      grid = true;
    } else if (arg == "--label") {
      const char *v = value();
      if (v == nullptr) {
        return usage(argv[0]);
      }
      label = v;
    } else if (arg == "--reference") {
      const char *v = value();
      auto list = v ? parseList(v) : std::vector<double>{};
      if (list.size() != 6) {
        std::fprintf(stderr, "error: --reference expects x,y,z,rx,ry,rz\n");
        return usage(argv[0]);
      }
      reference = std::move(list);
    } else if (arg == "--center") {
      const char *v = value();
      const auto pose = v ? mslam::parseInitialPose(v) : std::nullopt;
      if (!pose) {
        std::fprintf(stderr, "error: invalid --center\n");
        return usage(argv[0]);
      }
      center = pose;
    } else if (arg == "--grid-positions" || arg == "--grid-directions" ||
               arg == "--grid-headings") {
      const char *v = value();
      auto list = v ? parseList(v) : std::vector<double>{};
      if (list.empty()) {
        std::fprintf(stderr, "error: invalid %s\n", std::string(arg).c_str());
        return usage(argv[0]);
      }
      (arg == "--grid-positions"    ? grid_positions
       : arg == "--grid-directions" ? grid_directions
                                    : grid_headings) = std::move(list);
    } else if (arg == "--log-level") {
      const char *v = value();
      if (v == nullptr) {
        return usage(argv[0]);
      }
      try {
        log_level = mslam::parseLogLevel(v);
      } catch (const std::exception &) {
        std::fprintf(stderr, "error: invalid --log-level %s\n", v);
        return usage(argv[0]);
      }
    } else if (arg.size() > 1 && arg[0] == '-') {
      return usage(argv[0]);
    } else if (recording.empty()) {
      recording = std::string(arg);
    } else {
      return usage(argv[0]);
    }
  }
  if (config_path.empty() || map_path.empty() || recording.empty() ||
      repeats < 1) {
    return usage(argv[0]);
  }

  mslam::JsonConfig json_config(config_path);
  json_config.load();
  mslam::SlamConfiguration config = json_config.getConfig();
  mslam::LocalizationParameters &loc = config.localization;
  for (const auto &[key, parsed] : overrides) {
    if (!setInitKey(loc, key, parsed)) {
      std::fprintf(stderr, "error: --set: unknown or invalid key %s\n",
                   key.c_str());
      return 1;
    }
  }
  const unsigned num_threads = threads.value_or(config.parameters.num_threads);
  const unsigned num_scans = first_scans.value_or(loc.init_scans);

  auto logger = spdlog::default_logger();
  logger->set_level(log_level.value_or(spdlog::level::off));

  mslam::InitialAlignerParameters parameters =
      mslam::InitialAlignerParameters::fromLocalization(loc);
  if (loss_name == "huber" || loss_name == "cauchy") {
    parameters.loss_kind = loss_name == "huber" ? mslam::RobustLossKind::Huber
                                                : mslam::RobustLossKind::Cauchy;
    parameters.loss_scale = loss_scale;
  }

  // The map.
  auto file = mslam::readPlyPointCloudWithComments(map_path);
  for (const auto &warning :
       mslam::mapProvenanceWarnings(file.comments, config)) {
    std::printf("map warning: %s\n", warning.c_str());
  }
  mslam::LocalizationMapParameters map_parameters;
  map_parameters.voxel_size = config.map_parameters.resolution;
  map_parameters.max_points_per_voxel =
      config.map_parameters.max_points_per_voxel;
  map_parameters.search_radius =
      fine_radius.value_or(config.map_parameters.search_radius);
  map_parameters.coarse = mslam::coarseMapParameters(parameters, *logger);
  std::vector<std::shared_ptr<const mslam::PointCloud>> clouds;
  clouds.push_back(
      std::make_shared<const mslam::PointCloud>(std::move(file.cloud)));
  const auto build_start = std::chrono::steady_clock::now();
  const mslam::LocalizationMap map =
      mslam::LocalizationMap::forStartup(std::move(clouds), map_parameters);
  const double build_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - build_start)
                              .count();
  const auto &stats = map.statistics();
  const auto megabytes = [](std::size_t bytes) {
    return static_cast<double>(bytes) / (1024.0 * 1024.0);
  };
  std::printf("map: read %zu, fine %zu points in %zu voxels of %g m (%d "
              "voxels radius, %.1f MB pool + %.1f MB table), coarse %zu "
              "points in %zu voxels of %g m (%d voxels radius, %.1f MB + "
              "%.1f MB), built in %.0f ms\n",
              stats.points_read, stats.points_kept, stats.voxels,
              map_parameters.voxel_size, map_parameters.search_radius,
              megabytes(stats.pool_bytes), megabytes(stats.table_bytes),
              stats.coarse_points, stats.coarse_voxels,
              map_parameters.coarse->voxel_size,
              map_parameters.coarse->search_radius,
              megabytes(stats.coarse_pool_bytes),
              megabytes(stats.coarse_table_bytes), build_ms);

  // The window and the gravity direction.
  const mslam::PointCloud window =
      preprocess ? readPreprocessedFirstScans(recording, num_scans,
                                              config.preprocessor)
                 : mslam::readPbscanFirstScans(
                       recording, num_scans,
                       config.preprocessor.min_distance_to_center);
  const SpecificForce force = meanSpecificForce(
      recording, num_scans, config.preprocessor.points_per_second,
      config.imu_acceleration_scale);
  if (force.samples == 0) {
    std::fprintf(stderr,
                 "error: no IMU sample inside the window of the first "
                 "%u scans\n",
                 num_scans);
    return 1;
  }

  mslam::AlignmentHint hint;
  hint.pose = hint_override.value_or(loc.initial_pose);
  hint.position_sigma = position_sigma.value_or(loc.initial_position_sigma);
  hint.heading_sigma = heading_sigma.value_or(loc.initial_heading_sigma);

  mslam::InitialAligner aligner(parameters, logger, num_threads);
  if (grid) {
    return runGrid(aligner, map, window, force.mean, center.value_or(hint.pose),
                   reference, grid_positions, grid_directions, grid_headings,
                   hint.position_sigma, hint.heading_sigma, label);
  }
  std::optional<mslam::InitialAlignment> first_run;
  mslam::AlignmentTimes best_times;
  bool identical = true;
  for (unsigned r = 0; r < repeats; ++r) {
    mslam::InitialAlignment run =
        aligner.align(map.map(), map.coarseMap(), window, force.mean, hint);
    const auto &t = run.times;
    if (!first_run) {
      best_times = t;
      first_run = std::move(run);
    } else {
      best_times.thinning_ms = std::min(best_times.thinning_ms, t.thinning_ms);
      best_times.scoring_ms = std::min(best_times.scoring_ms, t.scoring_ms);
      best_times.coarse_ms = std::min(best_times.coarse_ms, t.coarse_ms);
      best_times.fine_ms = std::min(best_times.fine_ms, t.fine_ms);
      best_times.total_ms = std::min(best_times.total_ms, t.total_ms);
      identical = identical && sameResult(*first_run, run);
    }
  }
  const mslam::InitialAlignment &result = *first_run;

  std::printf("window: %u scans, %zu points, thinned to %zu (coarse %g m) and "
              "%zu (fine %g m)\n",
              num_scans, result.window_points, result.coarse_points,
              parameters.coarse_voxel, result.fine_points,
              parameters.fine_voxel);
  std::printf("imu: %zu samples, mean specific force %.6f %.6f %.6f (m/s^2)\n",
              force.samples, force.mean.x(), force.mean.y(), force.mean.z());
  std::printf("hint: %.3f %.3f %.3f heading %.4f rad (%.1f deg), sigma "
              "position %.3f m, heading %.4f rad (%.1f deg), threads %u\n",
              hint.pose.x, hint.pose.y, hint.pose.z, hint.pose.heading,
              degrees(hint.pose.heading), hint.position_sigma,
              hint.heading_sigma, degrees(hint.heading_sigma), num_threads);

  // The candidates by score: the order the coarse stage takes them in.
  std::vector<std::size_t> order(result.candidates.size());
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return result.candidates[a].score != result.candidates[b].score
               ? result.candidates[a].score > result.candidates[b].score
               : a < b;
  });
  std::printf("candidates: %zu, coarse refinements %zu, distinct results "
              "%zu; top scores (index: score of %zu coarse points, heading "
              "deg, offset m):",
              result.candidate_count, result.coarse_refinements,
              result.distinct_results, result.coarse_points);
  for (std::size_t k = 0; k < std::min<std::size_t>(5, order.size()); ++k) {
    const auto &c = result.candidates[order[k]];
    std::printf(" [%zu: %zu, %.0f, (%.1f %.1f)%s]", order[k], c.score,
                degrees(wrapAngle(c.heading)), c.offset.x(), c.offset.y(),
                c.refined ? " refined" : "");
  }
  std::printf("\n");

  std::printf("reason: %s\n", std::string(toString(result.reason)).c_str());
  if (result.has_pose) {
    printPose("pose:", result.pose);
    std::printf("\nfit: ");
    printFit(result.fit);
    std::printf("\n");
  } else {
    std::printf("pose: none\nfit: none\n");
  }
  for (std::size_t i = 0; i < result.results.size(); ++i) {
    const auto &entry = result.results[i];
    std::printf("result %zu: from candidate %zu, ", i, entry.candidate);
    printPose("coarse", entry.coarse_pose);
    printPose(", fine", entry.fine.pose);
    std::printf(", ");
    printFit(entry.fine.fit);
    std::printf("%s\n", entry.plausible ? "" : " (not plausible)");
  }
  if (result.runner_up) {
    printPose("runner-up:", result.runner_up->pose);
    std::printf(", ");
    printFit(result.runner_up->fit);
    std::printf(", uniqueness %.3f\n", result.uniqueness);
  } else {
    std::printf("runner-up: none, uniqueness inf\n");
  }
  if (result.has_information) {
    std::printf("information: translation %.5f, rotation %.5f m^2; "
                "eigenvalues %.1f %.1f %.1f %.1f %.1f %.1f (thresholds "
                "%.4f, %.4f)\n",
                result.translation_information, result.rotation_information,
                result.eigenvalues[0], result.eigenvalues[1],
                result.eigenvalues[2], result.eigenvalues[3],
                result.eigenvalues[4], result.eigenvalues[5],
                parameters.min_translation_information,
                parameters.min_rotation_information);
  } else {
    std::printf("information: none\n");
  }
  if (truth) {
    std::size_t nearest = 0;
    double nearest_cost = std::numeric_limits<double>::infinity();
    for (std::size_t c = 0; c < result.candidates.size(); ++c) {
      const auto &candidate = result.candidates[c];
      const double dx = hint.pose.x + candidate.offset.x() - truth->x;
      const double dy = hint.pose.y + candidate.offset.y() - truth->y;
      const double cost =
          std::hypot(dx, dy) / parameters.position_step +
          std::abs(wrapAngle(candidate.heading - truth->heading)) /
              parameters.heading_step;
      if (cost < nearest_cost) {
        nearest_cost = cost;
        nearest = c;
      }
    }
    const auto rank = static_cast<std::size_t>(
        std::find(order.begin(), order.end(), nearest) - order.begin());
    std::printf(
        "truth: nearest candidate %zu (score %zu) ranks %zu of %zu", nearest,
        result.candidates.empty() ? 0 : result.candidates[nearest].score,
        rank + 1, order.size());
    if (result.has_pose) {
      const Eigen::Affine3d truth_pose = [&] {
        Eigen::Affine3d pose = Eigen::Affine3d::Identity();
        pose.rotate(
            Eigen::AngleAxisd(truth->heading, Eigen::Vector3d::UnitZ()));
        pose.pretranslate(Eigen::Vector3d(truth->x, truth->y, truth->z));
        return pose;
      }();
      const Eigen::Vector3d dt =
          result.pose.translation() - truth_pose.translation();
      const double heading_error =
          wrapAngle(mslam::headingOf(result.pose.linear()) - truth->heading);
      std::printf("; result error %.3f mm in position, %.4f deg in heading",
                  1e3 * dt.norm(), degrees(heading_error));
    }
    std::printf("\n");
  }
  std::printf("times: thinning %.1f ms, scoring %.1f, coarse %.1f, fine %.1f, "
              "total %.1f (minimum of %u run%s)\n",
              best_times.thinning_ms, best_times.scoring_ms,
              best_times.coarse_ms, best_times.fine_ms, best_times.total_ms,
              repeats, repeats == 1 ? "" : "s");
  if (repeats > 1) {
    std::printf("repeats: %s\n", identical ? "identical" : "DIFFER");
  }
  return identical ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
