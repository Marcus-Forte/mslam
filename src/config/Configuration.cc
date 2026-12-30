#include "mslam/config/Configuration.hh"

namespace mslam {

namespace {

void writeSensors(std::ostream &os, const SlamConfiguration &config) {
  os << "IMU: " << config.with_imu << "\n"
     << "LIDAR: " << config.with_lidar << "\n"
     << "Camera: " << config.with_camera << "\n";
  if (config.camera_calibration) {
    os << "Camera Calibration: " << *config.camera_calibration << "\n";
  } else {
    os << "Camera Calibration: none\n";
  }
  os << "IMU Acceleration Scale: " << config.imu_acceleration_scale << "\n";
  if (config.imu_extrinsic) {
    os << "IMU Extrinsic: " << *config.imu_extrinsic << "\n";
  } else {
    os << "IMU Extrinsic: none (IMU frame = LiDAR frame)\n";
  }
  os << "Log Level: " << toString(config.log_level) << "\n"
     << "Scanner: " << config.remote_scanner << "\n";
  if (!config.runs_folder.empty()) {
    os << "Runs Folder: " << config.runs_folder << "\n";
  }
}

void writeMap(std::ostream &os, const MapParameters &map) {
  os << "# MAP Parameters #" << "\n"
     << "Map Type: " << "VoxelHash" << "\n"
     << "Map resolution: " << map.resolution << "\n"
     << "Max pts per voxel: " << map.max_points_per_voxel << "\n"
     << "Max map range: " << map.max_range << "\n"
     << "Max map voxels: " << map.max_voxels << "\n"
     << "Map search radius: " << map.search_radius << " voxels\n";
}

void writePreprocessor(std::ostream &os,
                       const PreprocessorParameters &preprocessor) {
  os << "# Preprocessor Parameters #" << "\n"
     << "Voxel Size: " << preprocessor.voxel_size << "\n"
     << "Min Distance To Center: " << preprocessor.min_distance_to_center
     << "\n"
     << "Downsample Filter: " << toString(preprocessor.downsample_filter)
     << "\n";
}

void writeSlam(std::ostream &os, const SlamConfiguration &config) {
  os << "# SLAM Parameters #" << "\n"
     << "Optimizer Iterations: " << config.parameters.opt_iterations << "\n"
     << "Registration Iterations: " << config.parameters.reg_iterations << "\n"
     << "Max Corr. Distance: " << config.parameters.max_correspondence_distance
     << "\n"
     << "IMU Fusion: " << toString(config.parameters.imu_fusion) << "\n"
     << "Registration Metric: "
     << toString(config.parameters.registration_metric) << "\n"
     << "Threads: " << config.parameters.num_threads << "\n"
     << "Strategy: " << toString(config.strategy) << "\n"
     << "Mode: " << toString(config.mode) << "\n";
}

void writeLocalization(std::ostream &os, const LocalizationParameters &loc) {
  os << "# Localization Parameters #" << "\n"
     << "Map: " << loc.map << "\n"
     << "Initial pose: [" << loc.initial_pose.x << " " << loc.initial_pose.y
     << " " << loc.initial_pose.z << " " << loc.initial_pose.heading
     << "] (x y z heading)\n"
     << "Initial position sigma: " << loc.initial_position_sigma << "\n"
     << "Initial heading sigma: " << loc.initial_heading_sigma << "\n";
}

void writePoseGraph(std::ostream &os, const PoseGraphParameters &pg) {
  os << "# Pose Graph Parameters #" << "\n"
     << "Keyframe distance: " << pg.keyframe_distance << "\n"
     << "Keyframe angle: " << pg.keyframe_angle << "\n"
     << "Keyframe max interval: " << pg.keyframe_max_interval_s << "\n"
     << "Mini map voxel size: " << pg.mini_map_voxel_size << "\n"
     << "Mini map max points per voxel: " << pg.max_points_per_voxel << "\n"
     << "Loop search radius: " << pg.loop_search_radius << "\n"
     << "Loop min separation: " << pg.loop_min_separation << "\n"
     << "Loop submap keyframes: " << pg.loop_submap_keyframes << "\n"
     << "Loop max RMS: " << pg.loop_max_rms << "\n"
     << "Loop min matched fraction: " << pg.loop_min_matched_fraction << "\n"
     << "Loop sigma translation: " << pg.loop_sigma_translation << "\n"
     << "Loop sigma rotation: " << pg.loop_sigma_rotation << "\n"
     << "Odometry sigma translation: " << pg.odometry_sigma_translation << "\n"
     << "Odometry sigma rotation: " << pg.odometry_sigma_rotation << "\n"
     << "Pose graph optimizer iterations: " << pg.optimizer_iterations << "\n"
     << "Pose graph synchronous: " << pg.synchronous << "\n";
}

} // namespace

std::ostream &operator<<(std::ostream &os, const SlamConfiguration &config) {
  writeSensors(os, config);
  writeMap(os, config.map_parameters);
  writePreprocessor(os, config.preprocessor);
  writeSlam(os, config);
  if (config.mode == SlamMode::Localization) {
    writeLocalization(os, config.localization);
  }
  if (config.strategy == SlamStrategy::PoseGraph) {
    writePoseGraph(os, config.pose_graph);
  }
  return os;
}

} // namespace mslam
