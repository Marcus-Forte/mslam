#include "mslam/slam/dense/DenseCloudReport.hh"

#include "mslam/slam/MapProvenance.hh"

#include <cstdio>
#include <sstream>

namespace mslam {

namespace {

/// The values of a calibration in one line: its file may change later.
std::string toText(const CameraCalibration &camera) {
  std::ostringstream text;
  const auto &t = camera.translation;
  const auto &r = camera.rotation;
  text << camera.width << "x" << camera.height << " fx " << camera.fx << " fy "
       << camera.fy << " cx " << camera.cx << " cy " << camera.cy
       << " translation [" << t[0] << " " << t[1] << " " << t[2]
       << "] rotation [" << r[0] << " " << r[1] << " " << r[2]
       << "] time_offset_ms " << camera.time_offset_ms;
  return text.str();
}

} // namespace

std::vector<std::string>
denseCloudProvenance(const DenseCloudArguments &arguments,
                     const DenseCloudInputs &inputs) {
  const DenseCloudParameters &parameters = inputs.parameters;
  const auto flag = [](bool value) { return value ? "true" : "false"; };
  std::vector<std::string> lines{
      provenanceLine("format_version",
                     provenanceInteger(kMapProvenanceVersion)),
      provenanceLine("source", "dense_cloud"),
      provenanceLine("preprocessor.min_distance_to_center",
                     provenanceFloat(parameters.min_distance)),
      provenanceLine("preprocessor.min_intensity",
                     provenanceFloat(parameters.min_intensity)),
      provenanceLine("preprocessor.points_per_second",
                     provenanceInteger(parameters.points_per_second)),
      provenanceLine("preprocessor.deskew", flag(parameters.deskew)),
      provenanceLine("preprocessor.deskew_translation",
                     flag(parameters.deskew_translation)),
      provenanceLine("dense.deskew_mode", toString(parameters.deskewMode())),
      provenanceLine("dense.voxel", provenanceFloat(parameters.voxel_size)),
      provenanceLine("dense.max_distance",
                     provenanceFloat(parameters.max_distance)),
      provenanceLine("dense.every", provenanceInteger(parameters.every)),
      provenanceLine("trajectory", arguments.trajectory_path),
      provenanceLine("recording", *arguments.recording_path),
      provenanceLine("config", arguments.config_path),
  };
  if (inputs.camera) {
    lines.push_back(provenanceLine("dense.color", *arguments.camera_path));
    lines.push_back(
        provenanceLine("dense.color.calibration", toText(*inputs.camera)));
  }
  return lines;
}

std::string noScanHasAPose(const DenseCloudArguments &arguments,
                           TrajectoryStamp stamp) {
  return "no scan of " + *arguments.recording_path + " has a pose in " +
         arguments.trajectory_path +
         (stamp == TrajectoryStamp::ScanEnd
              ? " (the scan end is matched to the row's time within "
                "--max-time-diff; is it the trajectory of this recording, "
                "and the config's preprocessor.points_per_second the one "
                "of that run?)"
              : " (timestamps are matched exactly; is it the trajectory of "
                "this recording?)");
}

std::string noPointHasAColor(const CloudColorizer::Stats &color) {
  if (color.frames == 0) {
    return "the recording has no camera frames";
  }
  const std::string frames = std::to_string(color.frames) + " camera frames";
  if (color.frames_without_pose == color.frames) {
    return "none of the " + frames +
           " was taken during the trajectory (are the camera and the LiDAR on "
           "the same clock?)";
  }
  if (color.frames_unreadable > 0) {
    return "none of the " + frames + " that show a point can be read";
  }
  return "none of the " + frames + " shows a point: is the calibration right?";
}

void printDenseCloudSummary(const DenseCloudArguments &arguments,
                            const DenseCloudInputs &inputs,
                            const WrittenDenseCloud &written) {
  const DenseCloudParameters &parameters = inputs.parameters;
  const auto &result = written.result;
  if (result.unmatched_rows > 0) {
    std::fprintf(stderr,
                 "warning: %zu of %zu trajectory rows match no scan of the "
                 "recording\n",
                 result.unmatched_rows, result.trajectory_rows);
  }
  const auto &stats = result.stats;
  std::printf("scans: recording=%zu with_pose=%zu used=%zu deskewed=%zu | "
              "trajectory rows=%zu unmatched=%zu\n",
              stats.scans, stats.scans_with_pose, stats.scans_used,
              stats.scans_deskewed, result.trajectory_rows,
              result.unmatched_rows);
  if (inputs.trajectory.stamp() == TrajectoryStamp::ScanEnd) {
    std::printf("match: scan end exact=%zu near=%zu unmatched=%zu (max time "
                "diff %.3f ms)\n",
                stats.matched_exact, stats.matched_near, result.unmatched_rows,
                static_cast<double>(parameters.max_time_diff_ns) * 1e-6);
  } else {
    std::printf("match: scan start exact=%zu near=%zu unmatched=%zu\n",
                stats.matched_exact, stats.matched_near, result.unmatched_rows);
  }
  std::printf("deskew: translation=%s translated=%zu rotation_only=%zu "
              "velocity_clamps=%zu\n",
              parameters.deskew && parameters.deskew_translation ? "on" : "off",
              stats.scans_translated, stats.scans_rotation_only,
              stats.velocity_clamps);
  std::printf("imu sync: scans=%zu uncovered=%zu splits=%zu stale_dropped=%zu "
              "overflow_dropped=%zu\n",
              result.sync.scans, result.sync.scans_uncovered,
              result.sync.splits, result.sync.stale_dropped,
              result.sync.overflow_dropped);
  if (result.color) {
    const auto &color = *result.color;
    std::printf("color: frames=%zu used=%zu unreadable=%zu without_pose=%zu | "
                "points with a colour=%zu of %zu (%.1f %%)\n",
                color.frames, color.frames_used, color.frames_unreadable,
                color.frames_without_pose, color.points_colored, color.points,
                100.0 * static_cast<double>(color.points_colored) /
                    static_cast<double>(color.points));
  }
  std::printf("points: read=%zu kept=%zu\n", stats.points_read,
              stats.points_kept);
  std::printf("out: %s size=%ju bytes (%.1f s)\n",
              arguments.output_path.c_str(), written.bytes, written.seconds);
}

} // namespace mslam
