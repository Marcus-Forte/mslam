// Offline driver of the localization start's InitialAligner
// (docs/localization_history.md, Step 4b), not registered with CTest: aligns
// the first scans of a recording against a saved map, from a hint, and prints
// what the aligner found. localization_align.py drives it and parses the
// output.
//
// Synopsis: the usage text in bench_align_options.hh. Options and output:
// readme, "`bench_align`: the localization start's initial alignment".
#include "PipelineReplay.hh"
#include "bench_align_options.hh"
#include "bench_align_report.hh"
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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using mslam::bench::AlignOptions;

struct SpecificForce {
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  std::size_t samples = 0;
};

// The mean accelerometer reading of the recording's IMU samples from the first
// window scan's stamp to its last point's time (the last window scan's stamp
// plus (points - 1) / points_per_second), times `imu_acceleration_scale`; only
// its direction is used. The file is read in order up to the first sample after
// that time.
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

/// The config file with the --set values in its `localization` block.
mslam::SlamConfiguration configure(const AlignOptions &options) {
  auto config = mslam::replay::loadSlamConfig(options.config_path);
  for (const auto &[key, value] : options.overrides) {
    if (!setInitKey(config.localization, key, value)) {
      throw std::runtime_error("--set: unknown or invalid key " + key);
    }
  }
  return config;
}

mslam::InitialAlignerParameters
alignerParameters(const AlignOptions &options,
                  const mslam::LocalizationParameters &localization) {
  auto parameters =
      mslam::InitialAlignerParameters::fromLocalization(localization);
  if (options.loss_name == "huber" || options.loss_name == "cauchy") {
    parameters.loss_kind = options.loss_name == "huber"
                               ? mslam::RobustLossKind::Huber
                               : mslam::RobustLossKind::Cauchy;
    parameters.loss_scale = options.loss_scale;
  }
  return parameters;
}

/// The maps of --map, built as a localization start builds them; prints the
/// provenance warnings and the `map:` line.
mslam::LocalizationMap
loadMaps(const AlignOptions &options, const mslam::SlamConfiguration &config,
         const mslam::InitialAlignerParameters &aligner_parameters,
         spdlog::logger &logger) {
  auto file = mslam::readPlyPointCloudWithComments(options.map_path);
  for (const auto &warning :
       mslam::mapProvenanceWarnings(file.comments, config)) {
    std::printf("map warning: %s\n", warning.c_str());
  }
  mslam::LocalizationMapParameters parameters;
  parameters.voxel_size = config.map_parameters.resolution;
  parameters.max_points_per_voxel = config.map_parameters.max_points_per_voxel;
  parameters.search_radius =
      options.fine_radius.value_or(config.map_parameters.search_radius);
  parameters.coarse = mslam::coarseMapParameters(aligner_parameters, logger);
  std::vector<std::shared_ptr<const mslam::PointCloud>> clouds;
  clouds.push_back(
      std::make_shared<const mslam::PointCloud>(std::move(file.cloud)));
  const auto build_start = std::chrono::steady_clock::now();
  auto map = mslam::LocalizationMap::forStartup(std::move(clouds), parameters);
  const double build_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - build_start)
                              .count();
  mslam::bench::printMap(map.statistics(), parameters, build_ms);
  return map;
}

/// What is aligned: the first scans' points and the gravity direction. The
/// points are readPbscanFirstScans(): the raw points of the first N scans
/// without the (0,0,0) misses and closer than `min_distance_to_center`, not
/// deskewed and not thinned or intensity filtered (the aligner thins them), the
/// cloud Step 0a measured. The pipeline's start gives the aligner the
/// preprocessed scans instead, so its window is smaller and its numbers differ;
/// --preprocess gives that window here.
struct Window {
  mslam::PointCloud points;
  SpecificForce force;
};

Window readWindow(const AlignOptions &options,
                  const mslam::SlamConfiguration &config, unsigned num_scans) {
  Window window;
  window.points = options.preprocess
                      ? readPreprocessedFirstScans(options.recording, num_scans,
                                                   config.preprocessor)
                      : mslam::readPbscanFirstScans(
                            options.recording, num_scans,
                            config.preprocessor.min_distance_to_center);
  window.force = meanSpecificForce(options.recording, num_scans,
                                   config.preprocessor.points_per_second,
                                   config.imu_acceleration_scale);
  if (window.force.samples == 0) {
    throw std::runtime_error("no IMU sample inside the window of the first " +
                             std::to_string(num_scans) + " scans");
  }
  return window;
}

mslam::AlignmentHint
alignmentHint(const AlignOptions &options,
              const mslam::LocalizationParameters &localization) {
  mslam::AlignmentHint hint;
  hint.pose = options.hint.value_or(localization.initial_pose);
  hint.position_sigma =
      options.position_sigma.value_or(localization.initial_position_sigma);
  hint.heading_sigma =
      options.heading_sigma.value_or(localization.initial_heading_sigma);
  return hint;
}

/// The grid of hints of one pair (--grid): prints one CSV line per run.
void runGrid(mslam::InitialAligner &aligner, const mslam::LocalizationMap &map,
             const Window &window, const mslam::AlignmentHint &base,
             const mslam::bench::GridOptions &grid) {
  const mslam::InitialPose center = grid.center.value_or(base.pose);
  std::optional<Eigen::Affine3d> reference_pose;
  if (grid.reference) {
    const auto &r = *grid.reference;
    reference_pose = mslam::toAffine(r[0], r[1], r[2], r[3], r[4], r[5]);
  }
  mslam::bench::printGridHeader();
  for (const double position : grid.positions) {
    const std::vector<double> dirs =
        position == 0.0 ? std::vector<double>{0.0} : grid.directions;
    for (const double direction : dirs) {
      for (const double heading : grid.headings) {
        mslam::AlignmentHint hint;
        const double rad = direction * std::numbers::pi / 180.0;
        hint.pose = {center.x + position * std::cos(rad),
                     center.y + position * std::sin(rad), center.z,
                     center.heading + heading * std::numbers::pi / 180.0};
        hint.position_sigma = base.position_sigma;
        hint.heading_sigma = base.heading_sigma;
        mslam::bench::printGridRow(grid.label, position, direction, heading,
                                   aligner.align(map.map(), map.coarseMap(),
                                                 window.points,
                                                 window.force.mean, hint),
                                   reference_pose);
      }
    }
  }
}

/// The first run of --repeats, the minimum times over all of them and whether
/// they all gave that result.
struct Repeated {
  mslam::InitialAlignment result;
  mslam::AlignmentTimes best_times;
  bool identical = true;
};

/// Keeps in @p best the lower of each time.
void keepMinimum(mslam::AlignmentTimes &best,
                 const mslam::AlignmentTimes &times) {
  best.thinning_ms = std::min(best.thinning_ms, times.thinning_ms);
  best.scoring_ms = std::min(best.scoring_ms, times.scoring_ms);
  best.coarse_ms = std::min(best.coarse_ms, times.coarse_ms);
  best.fine_ms = std::min(best.fine_ms, times.fine_ms);
  best.total_ms = std::min(best.total_ms, times.total_ms);
}

/// Aligns @p repeats times (at least once) with the same aligner.
Repeated alignRepeatedly(mslam::InitialAligner &aligner,
                         const mslam::LocalizationMap &map,
                         const Window &window, const mslam::AlignmentHint &hint,
                         unsigned repeats) {
  const auto align = [&] {
    return aligner.align(map.map(), map.coarseMap(), window.points,
                         window.force.mean, hint);
  };
  Repeated repeated;
  repeated.result = align();
  repeated.best_times = repeated.result.times;
  for (unsigned r = 1; r < repeats; ++r) {
    const mslam::InitialAlignment again = align();
    keepMinimum(repeated.best_times, again.times);
    repeated.identical =
        repeated.identical && sameResult(repeated.result, again);
  }
  return repeated;
}

int run(const AlignOptions &options) {
  const mslam::SlamConfiguration config = configure(options);
  const mslam::LocalizationParameters &loc = config.localization;
  const unsigned num_threads =
      options.threads.value_or(config.parameters.num_threads);
  const unsigned num_scans = options.first_scans.value_or(loc.init_scans);

  auto logger = spdlog::default_logger();
  logger->set_level(options.log_level.value_or(spdlog::level::off));

  const auto parameters = alignerParameters(options, loc);
  const mslam::LocalizationMap map =
      loadMaps(options, config, parameters, *logger);
  const Window window = readWindow(options, config, num_scans);
  const mslam::AlignmentHint hint = alignmentHint(options, loc);

  mslam::InitialAligner aligner(parameters, logger, num_threads);
  if (options.grid.enabled) {
    runGrid(aligner, map, window, hint, options.grid);
    return 0;
  }
  const Repeated repeated =
      alignRepeatedly(aligner, map, window, hint, options.repeats);
  const mslam::InitialAlignment &result = repeated.result;

  mslam::bench::printInputs(num_scans, result, parameters, window.force.samples,
                            window.force.mean, hint, num_threads);
  const auto order = mslam::bench::candidatesByScore(result);
  mslam::bench::printCandidates(result, order);
  mslam::bench::printOutcome(result);
  mslam::bench::printInformation(result, parameters);
  if (options.truth) {
    mslam::bench::printTruth(result, order, hint.pose, *options.truth,
                             parameters);
  }
  mslam::bench::printTimes(repeated.best_times, options.repeats);
  if (options.repeats > 1) {
    std::printf("repeats: %s\n", repeated.identical ? "identical" : "DIFFER");
  }
  return repeated.identical ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
  try {
    const auto options = mslam::bench::parseOptions(argc, argv);
    if (!options) {
      return mslam::bench::usage(argv[0]);
    }
    return run(*options);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
