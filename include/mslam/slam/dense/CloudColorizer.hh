#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/CameraConfig.hh"
#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/CameraView.hh"
#include "mslam/utils/Parallel.hh"

#include "msensor/interface/ICamera.hh"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/**
 * @brief Colours a cloud from the camera frames of its recording (library
 * slam_dense).
 *
 * The cloud is cut into patches of a few centimetres. Each takes one of all the
 * frames: of those that show it, with nothing nearer in front of it, the one
 * that should be sharpest and best placed there (CameraView::expectedError()).
 * That needs only the times of the frames, so the constructor does it. Then
 * addFrame() opens each frame that was chosen and gives the points of its
 * patches the pixel they project to.
 *
 * What moves while recording gets wrong colours: the image chosen may be from
 * another time than the point.
 */
class CloudColorizer {
public:
  /// The colour of a point that no frame shows.
  static constexpr Rgb kNoColor{128, 128, 128};
  /// The size of a patch in m, unless the points are farther apart.
  static constexpr float kPatchSize = 0.03F;
  static constexpr float kMinDepth = 0.2F; ///< m, along the view

  struct Stats {
    std::size_t frames = 0;
    std::size_t frames_without_pose = 0; ///< outside the trajectory
    std::size_t frames_used = 0;         ///< some point has its colour from it
    std::size_t frames_unreadable = 0;   ///< chosen, but no valid JPEG
    std::size_t points = 0;
    std::size_t points_colored = 0;
  };

  /// Chooses the frame of every point.
  /// @param trajectory stamped at the scan end.
  /// @param cloud in the frame of the trajectory; must outlive this object.
  /// @param point_spacing the distance (m) between points if the cloud was
  ///        thinned, else 0.
  /// @param frame_stamps the header stamps of the frames, in the order in which
  ///        addFrame() gets them.
  /// @param num_threads as ParallelExecutor's; changes no result.
  /// \throws std::invalid_argument for a trajectory stamped at the scan start:
  ///         the time of its poses is not known.
  CloudColorizer(const CameraCalibration &camera, const Trajectory &trajectory,
                 const PointCloud &cloud, float point_spacing,
                 std::span<const std::uint64_t> frame_stamps,
                 unsigned int num_threads = 0);

  /// The next frame. \throws std::runtime_error if its image has another size
  /// than the calibration, or if there are more frames than stamps.
  void addFrame(const msensor::CameraFrame &frame);

  /// One per point of the cloud; complete after the last frame.
  std::span<const Rgb> colors() const { return colors_; }
  const Stats &stats() const { return stats_; }

private:
  static constexpr std::uint32_t kNone =
      std::numeric_limits<std::uint32_t>::max();

  void makePatches(float size);
  void chooseFrames(float patch_size);
  void sortPointsByFrame();
  bool isInImage(const ImagePoint &point) const;

  CameraCalibration camera_;
  const PointCloud &cloud_;
  ParallelExecutor executor_;
  std::vector<std::optional<CameraView>> views_; ///< per frame
  std::vector<Point> patches_;                   ///< a point of each
  std::vector<std::uint32_t> patch_of_point_;    ///< or kNone
  std::vector<std::uint32_t> frame_of_patch_;    ///< or kNone
  // The points of frame f: points_[first_point_[f] .. first_point_[f + 1]).
  std::vector<std::uint32_t> points_;
  std::vector<std::size_t> first_point_;
  std::vector<Rgb> colors_;
  Stats stats_;
};

} // namespace mslam
