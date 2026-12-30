#pragma once

#include <array>
#include <filesystem>

namespace mslam {

/**
 * @brief A pinhole camera without lens distortion, and how it is mounted on the
 * LiDAR (a file as `config/camera_placeholder.jsonc`).
 *
 * It holds for one image pipeline only: another size, crop, focus or flip needs
 * other values. `run_viewer` reads the file too
 * (run_viewer/src/run_viewer/camera.py): keep the two in step.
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
};

/// Reads a camera calibration (JSON with comments). Every key is required.
/// \throws std::runtime_error if the file cannot be read or parsed, and for a
/// missing key, an unknown one or an invalid value; the message names the key.
CameraCalibration loadCameraCalibration(const std::filesystem::path &path);

} // namespace mslam
