#pragma once

#include <array>
#include <iosfwd>

namespace mslam {

class JsonSection;

/**
 * @brief A pinhole camera without lens distortion, and how it is mounted on the
 * LiDAR. Config key `camera_calibration` (optional; readme, "Camera
 * calibration"). The SLAM does not use it: it is for `dense_cloud --color` and
 * for `run_viewer`, which read it from a saved run.
 *
 * It holds for one image pipeline only: another size, crop, focus or flip needs
 * other values. `run_viewer` has a reader of its own
 * (run_viewer/src/run_viewer/camera.py): a change here needs one there.
 */
struct CameraCalibration {
  /// Size of the images, pixels.
  unsigned int width = 0;
  unsigned int height = 0;
  /// Pixels. The centre of the top left pixel is (0, 0), as in OpenCV.
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  /// Position of the camera in the LiDAR frame, m.
  std::array<double, 3> translation{0.0, 0.0, 0.0};
  /// Roll, pitch, yaw (rad, R = Rx * Ry * Rz) in the LiDAR frame, from a camera
  /// that looks along the LiDAR's +x with +z up in the image: that one is 0.
  std::array<double, 3> rotation{0.0, 0.0, 0.0};
  /// Added to the stamp of a frame, gives the time its image shows.
  double time_offset_ms = 0.0;

  bool operator==(const CameraCalibration &) const = default;
};

/// Writes every value, in one line.
std::ostream &operator<<(std::ostream &os, const CameraCalibration &camera);

/// Reads the block `camera_calibration`. Every key is required.
/// \throws std::runtime_error for a missing key, an unknown one or an invalid
/// value; the message names the key.
CameraCalibration parseCameraCalibration(JsonSection &block);

} // namespace mslam
