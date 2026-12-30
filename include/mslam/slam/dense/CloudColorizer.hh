#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/CameraConfig.hh"
#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/JpegImage.hh"

#include "msensor/interface/ICamera.hh"

#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <vector>

namespace mslam {

/// The camera's pose in the LiDAR frame: maps a point of the camera (x right,
/// y down, z along the view) to the LiDAR's axes.
Eigen::Affine3d lidarFromCamera(const CameraCalibration &camera);

/**
 * @brief Colours the clouds of a recording from its camera frames (library
 * slam_dense).
 *
 * Each cloud takes the one frame whose time is nearest, at most
 * kMaxFrameDistanceNs away. The camera's pose at that time comes from the
 * trajectory. A point gets the pixel it projects to; one that is behind the
 * camera or outside the image is dropped.
 *
 * Nothing tests whether another surface hides the point from the camera. That
 * is right only for a camera close to the LiDAR and a frame close in time.
 *
 * Give it the clouds and the frames in the order of the recording, then call
 * finish(). A cloud waits for the first frame that is newer than it.
 */
class CloudColorizer {
public:
  static constexpr std::uint64_t kMaxFrameDistanceNs = 100'000'000;
  /// The trajectory is not interpolated across a longer gap (four scans).
  static constexpr std::uint64_t kMaxPoseGapNs = 200'000'000;
  /// A cloud no longer waits when the recording is this far past it.
  static constexpr std::uint64_t kMaxWaitNs = 1'000'000'000;
  static constexpr std::size_t kMaxFrames = 64;
  static constexpr double kMinDepth = 0.05; ///< m, along the view

  struct Stats {
    std::size_t frames = 0; ///< given
    std::size_t frames_used = 0;
    std::size_t frames_unreadable = 0;   ///< chosen, but no valid JPEG
    std::size_t frames_without_pose = 0; ///< chosen, outside the trajectory
    std::size_t clouds = 0;
    std::size_t clouds_without_frame = 0; ///< none near, or not usable
    std::size_t points = 0;
    std::size_t points_colored = 0;
  };

  /// Receives the coloured points of a cloud, one colour per point, in the
  /// order the clouds were given. It may change both.
  using Sink = std::function<void(PointCloud &, std::vector<Rgb> &)>;

  /// @param trajectory stamped at the scan end; must outlive this object.
  /// \throws std::invalid_argument for one stamped at the scan start: the time
  ///         of its poses is not known.
  CloudColorizer(const CameraCalibration &camera, const Trajectory &trajectory,
                 Sink sink);

  /// \throws std::runtime_error if the image has another size than the
  ///         calibration.
  void addFrame(msensor::CameraFrame frame);
  /// @param cloud in the frame of the trajectory. @param time_ns the time it
  /// was measured, on the clock of the frames.
  void addCloud(PointCloud cloud, std::uint64_t time_ns);
  void finish();

  const Stats &stats() const { return stats_; }

private:
  struct Frame {
    std::uint64_t time_ns = 0; ///< with the offset of the calibration
    std::vector<std::uint8_t> jpeg;
    // Filled when a cloud first takes the frame.
    bool opened = false;
    std::optional<RgbImage> image;
    Eigen::Affine3d camera_from_map = Eigen::Affine3d::Identity();
  };
  struct Cloud {
    std::uint64_t time_ns = 0;
    PointCloud points;
  };

  void drain(bool flush);
  void color(const Cloud &cloud);
  /// The nearest frame, ready for use; nullptr if there is none.
  const Frame *frameFor(std::uint64_t time_ns);
  void open(Frame &frame);

  CameraCalibration camera_;
  Eigen::Affine3d lidar_from_camera_;
  const Trajectory &trajectory_;
  Sink sink_;
  std::deque<Frame> frames_; ///< by time
  std::deque<Cloud> clouds_;
  PointCloud colored_;
  std::vector<Rgb> colors_;
  Stats stats_;
};

} // namespace mslam
