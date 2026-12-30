#include "mslam/slam/dense/DenseCloudParameters.hh"

namespace mslam {

DenseCloudParameters
DenseCloudParameters::fromConfig(const SlamConfiguration &config) {
  DenseCloudParameters parameters;
  parameters.with_imu = config.with_imu;
  parameters.imu_extrinsic = config.imu_extrinsic;
  parameters.imu_acceleration_scale = config.imu_acceleration_scale;
  parameters.points_per_second = config.preprocessor.points_per_second;
  parameters.deskew = config.preprocessor.deskew;
  parameters.deskew_translation = config.preprocessor.deskew_translation;
  parameters.min_distance = config.preprocessor.min_distance_to_center;
  parameters.min_intensity = config.preprocessor.min_intensity;
  return parameters;
}

} // namespace mslam
