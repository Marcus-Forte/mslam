#pragma once

#include "msensor/interface/ICamera.hh"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace mslam {

/**
 * @brief One camera image for each keyframe, chosen as the frames arrive.
 *
 * A frame belongs to the first scan that ends at or after its stamp, and only
 * if that scan had started by then: a frame taken between two scans belongs to
 * none. Of the frames of a keyframe's scans the one with the smallest (turn
 * rate, stamp) is held, the others are released at once. Frames and scans may
 * arrive in any order relative to each other; a frame newer than the last scan
 * waits for its scan (at most kMaxWaiting, then the oldest goes).
 *
 * Not thread-safe: the pipeline's thread only.
 */
class KeyframeImages {
public:
  static constexpr std::size_t kMaxWaiting = 64;
  /// A frame this far before the first scan or after the last one counts as
  /// outside the run (another clock).
  static constexpr std::int64_t kOutsideMarginNs = 1'000'000'000;

  struct ScanWindow {
    std::int64_t start_ns = 0;           ///< first point
    std::int64_t end_ns = 0;             ///< last point
    std::optional<std::size_t> keyframe; ///< run-wide id; none in localization
    /// Mean |gyro| (rad/s) of the scan's IMU window; infinity without a sample.
    double turn_rate = 0.0;
  };
  struct Counts {
    std::size_t frames = 0;  ///< given to addFrame()
    std::size_t inside = 0;  ///< of those, in a scan
    std::size_t outside = 0; ///< of those, outside the run
  };

  /// Scans in time order. A scan that ends before the last one (the clock went
  /// back) replaces the newer ones.
  void addScan(const ScanWindow &scan);
  /// Never null. Any order.
  void addFrame(std::shared_ptr<const msensor::CameraFrame> frame);
  /// Null if keyframe @p keyframe has none.
  std::shared_ptr<const msensor::CameraFrame> image(std::size_t keyframe) const;
  Counts counts() const;
  void clear();

private:
  struct Waiting {
    std::int64_t stamp_ns = 0;
    std::shared_ptr<const msensor::CameraFrame> frame;
  };
  struct Chosen {
    double turn_rate = 0.0;
    std::int64_t stamp_ns = 0;
    std::shared_ptr<const msensor::CameraFrame> frame; ///< null: none
  };

  /// Matches a frame that is not newer than the last scan.
  void place(const Waiting &waiting);

  std::deque<ScanWindow> scans_; ///< by end_ns
  std::deque<Waiting> waiting_;
  std::vector<Chosen> chosen_; ///< by keyframe id
  /// The stamps of the frames that fit no scan.
  std::vector<std::int64_t> unmatched_;
  std::size_t frames_ = 0;
  std::size_t inside_ = 0;
};

} // namespace mslam
