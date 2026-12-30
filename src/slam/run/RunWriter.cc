#include "mslam/slam/run/RunWriter.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/NormalEstimator.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/utils/BuildInfo.hh"

#include "jsoncpp/json/writer.h"

#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <fmt/format.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>
#include <utility>

namespace mslam {

namespace {

// @p what failed on a file: with the system's reason when errno, set to 0
// before the file was touched, has one.
std::runtime_error fileError(const std::string &what) {
  const int error = errno;
  return std::runtime_error(
      error == 0 ? what : what + ": " + std::system_category().message(error));
}

std::ofstream openNewFile(const std::filesystem::path &path) {
  errno = 0;
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  if (!file) {
    throw fileError("cannot open " + path.string() + " for writing");
  }
  return file;
}

// The whole of a file of bytes.
void writeBytes(const std::filesystem::path &path, std::string_view bytes) {
  std::ofstream file = openNewFile(path);
  errno = 0;
  file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  file.close();
  if (!file) {
    throw fileError("writing " + path.string() + " failed");
  }
}

void makeDirectory(const std::filesystem::path &path) {
  std::error_code error;
  std::filesystem::create_directory(path, error);
  if (error) {
    throw std::runtime_error("cannot create " + path.string() + ": " +
                             error.message());
  }
}

// Waits until the file system of `folder` has what was written to it.
void syncFolder(const std::filesystem::path &folder) {
  const int descriptor = ::open(folder.c_str(), O_RDONLY | O_DIRECTORY);
  const bool synced = descriptor >= 0 && ::syncfs(descriptor) == 0;
  const int error = errno;
  if (descriptor >= 0) {
    ::close(descriptor);
  }
  if (!synced) {
    throw std::runtime_error("cannot sync " + folder.string() + ": " +
                             std::system_category().message(error));
  }
}

// The PLY of @p chunks into @p file, closed and checked.
std::uintmax_t
writeCloudFile(std::ofstream &file, const std::string &path,
               std::span<const std::shared_ptr<const PointCloud>> chunks,
               std::span<const std::string> comments,
               std::span<const Eigen::Vector3f> normals = {}) {
  std::uintmax_t bytes = 0;
  errno = 0;
  try {
    bytes = writePlyPointCloud(file, chunks, comments, normals);
    file.close();
  } catch (const std::exception &error) {
    // A stream that failed says less than the system does.
    if (file) {
      throw std::runtime_error("writing " + path + ": " + error.what());
    }
  }
  if (!file) {
    throw fileError("writing " + path + " failed");
  }
  return bytes;
}

// The normal of every point of @p chunks, in order, in a map filled with them
// as the localization loader fills it: what it would compute, bit for bit.
std::vector<Eigen::Vector3f>
mapNormals(std::span<const std::shared_ptr<const PointCloud>> chunks,
           const MapParameters &parameters) {
  VoxelHashMap map(parameters.resolution, parameters.max_points_per_voxel);
  map.setNumAdjacentVoxelSearch(parameters.search_radius);
  for (const auto &chunk : chunks) {
    if (chunk) {
      map.addScan(*chunk);
    }
  }
  std::vector<Eigen::Vector3f> normals;
  for (const auto &chunk : chunks) {
    if (!chunk) {
      continue;
    }
    for (const Point &point : *chunk) {
      const auto estimate = NormalEstimator::estimate(map, point);
      // Zero is "none stored": the same rule as in the map.
      normals.push_back(estimate.complete
                            ? estimate.normal
                            : Eigen::Vector3f(Eigen::Vector3f::Zero()));
    }
  }
  return normals;
}

std::string keyframeNumber(std::size_t id) { return fmt::format("{:04}", id); }

std::string imagePath(std::size_t id) {
  return "images/" + keyframeNumber(id) + ".jpg";
}

// keyframes.csv, keyframes/ and images/.
void writeKeyframes(const std::filesystem::path &folder,
                    const RunGraph &graph) {
  makeDirectory(folder / "keyframes");
  if (std::ranges::any_of(graph.keyframes, [](const RunKeyframe &keyframe) {
        return keyframe.image != nullptr;
      })) {
    makeDirectory(folder / "images");
  }

  std::string csv = "id,timestamp_ns,x,y,z,qx,qy,qz,qw,image,"
                    "image_timestamp_ns\n";
  for (std::size_t id = 0; id < graph.keyframes.size(); ++id) {
    const RunKeyframe &keyframe = graph.keyframes[id];
    std::string image = ",";
    if (keyframe.image) {
      const auto &jpeg = keyframe.image->jpeg;
      writeBytes(folder / imagePath(id),
                 {reinterpret_cast<const char *>(jpeg.data()), jpeg.size()});
      image =
          fmt::format("{},{}", imagePath(id), keyframe.image->header.timestamp);
    }
    csv += fmt::format("{},{},{},{}\n", id, keyframe.stamp_ns,
                       formatTumPose(keyframe.pose, ','), image);

    const std::vector<std::string> comments = {
        provenanceLine("format_version", std::to_string(kMapProvenanceVersion)),
        provenanceLine("frame", "keyframe"),
        provenanceLine("keyframe", std::to_string(id))};
    const std::filesystem::path path =
        folder / "keyframes" / (keyframeNumber(id) + ".ply");
    std::ofstream file = openNewFile(path);
    writeCloudFile(file, path.string(), {&keyframe.view, 1}, comments);
  }
  writeBytes(folder / "keyframes.csv", csv);
}

void writeEdges(const std::filesystem::path &folder, const RunGraph &graph) {
  std::string csv = "from,to,kind,x,y,z,qx,qy,qz,qw,rms,matched_fraction\n";
  for (const PoseEdge &edge : graph.edges) {
    const bool loop = edge.kind == EdgeKind::Loop;
    csv += fmt::format("{},{},{},{},{}\n", edge.from, edge.to,
                       loop ? "loop" : "odometry",
                       formatTumPose(edge.measured, ','),
                       loop ? fmt::format("{:.6f},{:.6f}", edge.verify_rms,
                                          edge.verify_matched_fraction)
                            : std::string(","));
  }
  writeBytes(folder / "edges.csv", csv);
}

RunCounts countsOf(const RunData &run) {
  RunCounts counts;
  counts.poses = run.trajectory.size();
  if (run.has_map) {
    for (const auto &chunk : run.map) {
      counts.map_points += chunk ? chunk->size() : 0;
    }
  }
  counts.keyframes = run.graph.keyframes.size();
  for (const PoseEdge &edge : run.graph.edges) {
    ++(edge.kind == EdgeKind::Loop ? counts.loop_closures
                                   : counts.odometry_edges);
  }
  counts.images = static_cast<std::size_t>(std::ranges::count_if(
      run.graph.keyframes,
      [](const RunKeyframe &keyframe) { return keyframe.image != nullptr; }));
  return counts;
}

Json::Value toJson(const RunCounts &counts) {
  Json::Value json(Json::objectValue);
  json["poses"] = Json::UInt64{counts.poses};
  json["map_points"] = Json::UInt64{counts.map_points};
  json["keyframes"] = Json::UInt64{counts.keyframes};
  json["odometry_edges"] = Json::UInt64{counts.odometry_edges};
  json["loop_closures"] = Json::UInt64{counts.loop_closures};
  json["images"] = Json::UInt64{counts.images};
  return json;
}

Json::Value hashedFile(const std::string &path, const std::string &hash) {
  Json::Value json(Json::objectValue);
  json["path"] = path;
  json["hash"] = "fnv1a64:" + hash;
  return json;
}

std::string runJson(const RunInfo &info, const RunCounts &counts) {
  Json::Value json(Json::objectValue);
  json["format_version"] = kRunFormatVersion;
  json["mslam_commit"] = info.commit;
  json["config"] = info.config_path;
  Json::Value &overrides = json["overrides"] = Json::Value(Json::arrayValue);
  for (const ConfigOverride &setting : info.overrides) {
    Json::Value item(Json::objectValue);
    item["key"] = setting.key;
    item["value"] = setting.value;
    item["from"] = setting.from;
    overrides.append(std::move(item));
  }
  if (info.source.live) {
    json["sensor"] = info.source.name;
  } else {
    json["recording"] = hashedFile(info.source.name, info.source.hash);
  }
  json["strategy"] = std::string(toString(info.strategy));
  json["frame"] = info.map_frame ? "map" : "odom";
  Json::Value &modes = json["modes"] = Json::Value(Json::arrayValue);
  for (const ModeSegment &segment : info.modes) {
    Json::Value item(Json::objectValue);
    item["mode"] = std::string(toString(segment.mode));
    if (segment.start_ns) {
      item["first_scan_ns"] = Json::Int64{*segment.start_ns};
    }
    modes.append(std::move(item));
  }
  if (info.loaded_map) {
    json["loaded_map"] =
        hashedFile(info.loaded_map->path, info.loaded_map->hash);
  }
  json["counts"] = toJson(counts);

  Json::StreamWriterBuilder builder;
  builder["indentation"] = "  ";
  return Json::writeString(builder, json) + "\n";
}

} // namespace

RunData collectRun(const SlamPipeline &pipeline,
                   const SlamConfiguration &config, const ConfigSource &source,
                   RunSource run_source) {
  const SlamConfiguration start = startConfiguration(config, pipeline);
  RunData run;
  RunInfo &info = run.info;
  info.commit = buildCommit();
  info.config_path = source.path;
  info.overrides = source.overrides;
  info.source = std::move(run_source);
  info.strategy = start.strategy;
  // The rule of mapProvenanceComments().
  info.map_frame = start.strategy == SlamStrategy::PoseGraph ||
                   start.mode == SlamMode::Localization;
  info.modes = pipeline.modeSegments();
  if (!pipeline.localizationMapPath().empty()) {
    info.loaded_map = {pipeline.localizationMapPath(),
                       pipeline.localizationMapHash()};
  }

  run.config_text = source.text;
  run.tum = describeTumExport(config, source.path, pipeline);
  run.trajectory =
      resolveTrajectory(pipeline.scanRecords(), pipeline.backendResult().get());
  run.has_map = std::ranges::any_of(info.modes, [](const ModeSegment &segment) {
    return segment.mode == SlamMode::Mapping && segment.start_ns.has_value();
  });
  run.map_comments =
      mapProvenanceComments(start, info.source.name, source.path);
  run.map_parameters = start.map_parameters;
  if (run.has_map) {
    run.map = pipeline.mapClouds();
  }
  run.graph = pipeline.runGraph();
  return run;
}

void checkConfigSource(const SlamConfiguration &config,
                       const ConfigSource &source) {
  const std::string what = "the run folder could not give this configuration "
                           "again from " +
                           source.path + " and the recorded overrides";
  bool same = false;
  try {
    same = parseConfig(source.text,
                       std::filesystem::path(source.path).parent_path(),
                       source.overrides) == config;
  } catch (const std::exception &error) {
    throw std::runtime_error(what + ": " + error.what());
  }
  if (!same) {
    throw std::runtime_error(what + ": a setting changed without being "
                                    "recorded");
  }
}

std::optional<std::string>
cameraClockWarning(const KeyframeImages::Counts &counts) {
  if (counts.outside == 0) {
    return std::nullopt;
  }
  std::string text = std::to_string(counts.outside) + " of " +
                     std::to_string(counts.frames) +
                     " camera frames are stamped outside the run and were "
                     "left out";
  if (counts.inside == 0) {
    text += "; none is inside it: the camera seems to be on another clock "
            "than the LiDAR";
  }
  return text;
}

RunWriter::RunWriter(const std::filesystem::path &folder) {
  std::string name = folder.string();
  while (name.size() > 1 && name.back() == '/') {
    name.pop_back();
  }
  folder_ = name;
  if (folder_.empty()) {
    throw std::runtime_error("the run folder has no name");
  }
  // The creation is the check: of two programs saving under one name, only one
  // creates the folder.
  std::error_code error;
  bool created = false;
  if (folder_.has_parent_path()) {
    std::filesystem::create_directories(folder_.parent_path(), error);
  }
  if (!error) {
    created = std::filesystem::create_directory(folder_, error);
  }
  if (created) {
    return;
  }
  std::error_code ignored;
  // symlink_status: a link that leads nowhere is in the way too.
  if (std::filesystem::exists(
          std::filesystem::symlink_status(folder_, ignored))) {
    const bool empty = std::filesystem::is_directory(folder_, ignored) &&
                       std::filesystem::is_empty(folder_, ignored);
    throw std::runtime_error(name + " already exists" +
                             (empty ? " (it is an empty folder)" : "") +
                             "; a run is saved into a new folder");
  }
  throw std::runtime_error("cannot create " + name + ": " + error.message());
}

RunWriter::~RunWriter() {
  // remove() leaves a folder with something in it.
  std::error_code ignored;
  std::filesystem::remove(folder_, ignored);
}

RunCounts RunWriter::save(const RunData &run) {
  if (run.trajectory.empty()) {
    throw std::runtime_error("no scan has a pose, so there is nothing to save");
  }
  writeBytes(folder_ / "config.jsonc", run.config_text);

  const std::filesystem::path trajectory = folder_ / "trajectory.tum";
  std::ofstream tum = openNewFile(trajectory);
  writeTrajectoryFile(tum, trajectory.string(), run.tum, run.trajectory);

  if (run.has_map) {
    const std::filesystem::path map = folder_ / "map.ply";
    std::ofstream file = openNewFile(map);
    writeMapFile(file, map.string(), run.map, run.map_parameters,
                 run.map_comments);
  }
  if (!run.graph.keyframes.empty()) {
    writeKeyframes(folder_, run.graph);
    writeEdges(folder_, run.graph);
  }

  // run.json marks a complete run: it is written once the rest is on disk.
  syncFolder(folder_);
  const RunCounts counts = countsOf(run);
  const std::filesystem::path json = folder_ / "run.json";
  try {
    writeBytes(json, runJson(run.info, counts));
    syncFolder(folder_);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(json, ignored);
    throw;
  }
  return counts;
}

void writeTrajectoryFile(std::ofstream &file, const std::string &path,
                         const TumExportInfo &info,
                         std::span<const StampedPose> poses) {
  errno = 0;
  try {
    writeTumTrajectory(file, info, poses);
    file.close();
  } catch (const std::exception &error) {
    if (file) {
      throw std::runtime_error("writing " + path + ": " + error.what());
    }
  }
  if (!file) {
    throw fileError("writing " + path + " failed");
  }
}

std::uintmax_t
writeMapFile(std::ofstream &file, const std::string &path,
             std::span<const std::shared_ptr<const PointCloud>> chunks,
             const MapParameters &map, std::span<const std::string> comments) {
  const auto normals = mapNormals(chunks, map);
  std::vector<std::string> lines(comments.begin(), comments.end());
  lines.push_back(
      provenanceLine("normals.hash", mapNormalsHash(chunks, normals)));
  return writeCloudFile(file, path, chunks, lines, normals);
}

} // namespace mslam
