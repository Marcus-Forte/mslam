#pragma once

// Saving a run as one folder (library slam_run), and the writers it shares with
// the --tum, -t and --save-map options.

#include "mslam/common/Points.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/RunGraph.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "mslam/slam/run/RunFolder.hh"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <span>
#include <string>
#include <vector>

namespace mslam {

class SlamPipeline;

/// What is saved of a finished run. Plain data, no pipeline: save() may run on
/// any thread.
struct RunData {
  RunInfo info; ///< save() fills the counts
  std::string config_text;
  TumExportInfo tum;
  std::vector<StampedPose> trajectory;
  bool has_map = false; ///< a mapping segment has a scan: map.ply is written
  std::vector<std::string> map_comments;
  std::span<const PointCloud> map; ///< not owned: must outlive save()
  RunGraph graph;
};

/// @p config with the start mode and the loaded map the pipeline has now: a
/// Reset turns a localization run into a mapping run that no longer has the
/// map. What the headers of a run's files are made from.
SlamConfiguration startConfiguration(SlamConfiguration config,
                                     const SlamPipeline &pipeline);

/// What to save of @p pipeline's run. Call it from the SLAM thread, after
/// SlamPipeline::finish(). The caller adds the map's points (RunData::map).
RunData collectRun(const SlamPipeline &pipeline,
                   const SlamConfiguration &config, const ConfigSource &source,
                   RunSource run_source);

/// Checks that a run folder would describe @p config: that the file's text and
/// the recorded overrides give it again.
/// \throws std::runtime_error if they do not.
void checkConfigSource(const SlamConfiguration &config,
                       const ConfigSource &source);

/// Writes one run into a new folder. Not copyable.
class RunWriter {
public:
  /// Creates @p folder and its parents. A trailing `/` is dropped.
  /// \throws std::runtime_error if something of that name exists (an empty
  ///         folder too), or it cannot be created.
  explicit RunWriter(std::filesystem::path folder);
  /// Removes the folder if it is still empty.
  ~RunWriter();
  RunWriter(const RunWriter &) = delete;
  RunWriter &operator=(const RunWriter &) = delete;

  const std::filesystem::path &folder() const { return folder_; }

  /// Writes every file of the run and, once they are on disk, run.json.
  /// \throws std::runtime_error naming the file that failed (there is no
  ///         run.json then), or for a run without a trajectory row (nothing is
  ///         written).
  RunCounts save(const RunData &run);

private:
  std::filesystem::path folder_;
};

/// Writes a TUM file into @p file, closes it and checks it.
/// \throws std::runtime_error naming @p path.
void writeTrajectoryFile(std::ofstream &file, const std::string &path,
                         const TumExportInfo &info,
                         std::span<const StampedPose> poses);

/// Writes @p chunks as a PLY into @p file (opened binary), closes it and checks
/// it. Returns the number of bytes.
/// \throws std::runtime_error naming @p path.
std::uintmax_t writeMapFile(std::ofstream &file, const std::string &path,
                            std::span<const PointCloud> chunks,
                            std::span<const std::string> comments);

} // namespace mslam
