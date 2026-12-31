#pragma once

// A run saved as one folder (library slam_run): what its run.json says, and the
// readers. The files of the folder are RunWriter's (RunWriter.hh).

#include "mslam/config/ConfigChecks.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/slam/ScanTrajectory.hh"

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace mslam {

/// The `format_version` of run.json this build writes; it reads 1 up to this.
/// 2: map.ply has normals.
/// 3: recording.pbscan, the raw sensor data, may be there.
inline constexpr int kRunFormatVersion = 3;

/// The raw sensor data of a live run, in its folder when it was stored.
inline constexpr const char *kRunRecordingFile = "recording.pbscan";

/// What the scans of a run came from.
struct RunSource {
  bool live = false;
  std::string name; ///< the recording's path or the sensor's address, as typed
  std::string hash; ///< of the recording, 16 hex digits; empty for a live run
};

/// The map a run started in.
struct RunMap {
  std::string path;
  std::string hash;
};

struct RunCounts {
  std::size_t poses = 0;
  std::size_t map_points = 0;
  std::size_t keyframes = 0;
  std::size_t odometry_edges = 0;
  std::size_t loop_closures = 0;
  std::size_t images = 0;
};

/// The content of run.json.
struct RunInfo {
  std::string commit; ///< buildCommit() of the program that saved it
  std::string config_path;
  std::vector<ConfigOverride> overrides;
  RunSource source;
  SlamStrategy strategy = SlamStrategy::Odometry;
  bool map_frame = false; ///< the poses' frame: map, else odom
  std::vector<ModeSegment> modes;
  /// Set when the run started in a loaded map.
  std::optional<RunMap> loaded_map;
  RunCounts counts;
};

/// Reads the run.json of @p folder.
/// \throws std::runtime_error for a folder without one (a save that was cut
///         short, or no run), and naming the file when it does not parse, a
///         field is missing or wrong, or it has another format version.
RunInfo openRun(const std::filesystem::path &folder);

/// The map file @p path stands for: for a directory, a run folder (openRun()),
/// its map.ply; any other path is returned as it is.
/// \throws std::runtime_error as openRun(), and for a run without a map.
std::filesystem::path resolveMapFile(const std::filesystem::path &path);

/// For a program about to write @p file: a file that exists and belongs to a
/// saved run is not overwritten. It belongs to one if its folder, or the one
/// above its `keyframes/` or `images/`, has a run.json; symbolic links are
/// followed. A new file in a run folder is allowed. Call it before anything is
/// opened.
/// \throws std::runtime_error naming the file and the run.
void refuseToOverwriteRunFile(const std::filesystem::path &file);

/// For `--save-map`: @p file must not be the map that a localization start of
/// @p config reads, by any path or link to it. Call it before anything is
/// opened.
/// \throws std::runtime_error naming both, and as resolveMapFile().
void refuseToOverwriteLoadedMap(const std::filesystem::path &file,
                                const SlamConfiguration &config);

/// The configuration of the run: config.jsonc with the overrides of @p info, a
/// relative path of the file resolved as for the original one.
/// \throws std::runtime_error naming the file.
SlamConfiguration loadRunConfiguration(const std::filesystem::path &folder,
                                       const RunInfo &info);

/// Checks that @p recording is the one the run was made from. False for a live
/// run, which has nothing to check against.
/// \throws std::runtime_error if it has another hash or cannot be read.
bool checkRecording(const RunInfo &info,
                    const std::filesystem::path &recording);

} // namespace mslam
