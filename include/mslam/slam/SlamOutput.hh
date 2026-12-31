#pragma once

#include "mslam/common/Points.hh"
#include "mslam/common/State.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/slam/LocalizationStatus.hh"
#include "mslam/slam/PoseTrust.hh"
#include "mslam/slam/RunStatus.hh"

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>

namespace mslam {

/// What the pose-graph back end reports for the status RPC.
struct GraphStatus {
  SlamStrategy strategy = SlamStrategy::Odometry;
  std::uint64_t graph_version = 0;
  /// The back end's keyframes. After a switch from localization to mapping the
  /// keyframe stream also carries the background keyframes (one per cloud of
  /// the frozen map, ids 0..m-1, identity pose); this count does not include
  /// them, so it can be lower than the stream's.
  std::size_t keyframes = 0;
  std::size_t loop_closures = 0; ///< accepted loop edges
};

/// Where the SLAM pipeline publishes its results. Implemented by the gRPC
/// server; tests and benchmarks use their own. All calls
/// come from the SLAM thread.
class ISlamOutput {
public:
  virtual ~ISlamOutput() = default;

  virtual void updatePose(const Pose3D &pose) = 0;

  /// The latest scan, transformed into the map frame. Ownership is handed over.
  virtual void updateTransformedScan(PointCloud scan) = 0;

  /// The points the last scan added to the map. Ownership is handed over.
  virtual void updateMapIncrement(PointCloud increment) = 0;

  /// A map increment that is already shared (the pose-graph back end re-sends
  /// its rendered keyframe clouds this way). The default copies it into the
  /// owning overload; an output that stores shared clouds should override this
  /// to keep the pointer, which makes a re-send O(1) per chunk.
  virtual void updateMapIncrement(std::shared_ptr<const PointCloud> increment) {
    updateMapIncrement(PointCloud(*increment));
  }

  /// The pose-graph back end published a new result; also called without a
  /// run, with the strategy of the next one. Never called by an odometry run.
  /// The default ignores it.
  virtual void updateGraphStatus(const GraphStatus &) {}

  /// The mode the pipeline runs in. Called once at construction, in every mode
  /// (so a status reader knows the mode before the first scan), and later at
  /// each runtime switch. The default ignores it.
  virtual void updateMode(SlamMode /*mode*/) {}

  /// The localization status (see LocalizationStatus): once per scan in
  /// localization, and whenever something changes (a control request ended, a
  /// mode switch), also in mapping, where only the request fields mean
  /// something. A small copy; keep the call cheap. The default ignores it.
  virtual void updateLocalizationStatus(const LocalizationStatus & /*status*/) {
  }

  /// The trust in the pose (readme, "Trust in the pose"): once per registered
  /// mapping scan (every scan but the seeds); in localization the value of a
  /// scan that ends in Tracking, and nullopt whenever the state is not
  /// Tracking.
  virtual void updateTrust(const std::optional<PoseTrust> & /*trust*/) {}

  /// What was published before (map, keyframes, mode, localization status and
  /// trust) is stale: a run has ended.
  virtual void reset() = 0;

  /// Only the accumulated map is stale: the pose-graph back end is about to
  /// re-send it (after an optimization moved the keyframes). Keyframes sent
  /// through addKeyframe() stay valid. The default is a full reset().
  virtual void clearMap() { reset(); }

  /// A new keyframe sequence starts (the pipeline switched to mapping with the
  /// pose-graph strategy, docs/localization_history.md "Switching modes at
  /// runtime"): the keyframes sent so far and their pose table are stale, and
  /// the next addKeyframe() has id 0 again. Unlike reset() the point map and
  /// its epoch stay: the points already published remain valid (they are the
  /// background of the new segment). The default ignores it.
  virtual void resetKeyframes() {}

  /// Pose-graph strategy: keyframe @p id (consecutive from 0 since the last
  /// reset() or resetKeyframes()) with its mini map in the keyframe's own frame
  /// and its pose in the map frame. Sent once per keyframe. Never called for
  /// odometry. After a switch to mapping the first ids are the fixed
  /// background keyframes (the clouds published before, pose identity), then
  /// the back end's keyframes with their ids offset by the number of those.
  virtual void addKeyframe(std::uint64_t /*id*/,
                           const Eigen::Affine3d & /*pose*/,
                           std::shared_ptr<const PointCloud> /*cloud*/) {}

  /// Pose-graph strategy: an optimization moved the keyframes; @p poses holds
  /// the map-frame pose of keyframes [0, poses.size()). Never called for
  /// odometry.
  virtual void updateKeyframePoses(std::uint64_t /*graph_version*/,
                                   std::span<const Eigen::Affine3d> /*poses*/) {
  }
};

/// Control of the live program's runs, callable from any thread (the gRPC
/// server's handlers).
///
/// requestSetPose() and requestSetMode() return at once with a request id (one
/// counter per run, from 1; 0 is the start hints), or nullopt without a run,
/// and never block on the SLAM thread, which applies them between two scans.
/// What a request came to is told later, through
/// ISlamOutput::updateLocalizationStatus(), by id: applied, a no-op, refused
/// (with the reason) or superseded. The latest request of a kind wins: a newer
/// one replaces a pending one, which ends as superseded and never runs.
class ISlamControl {
public:
  virtual ~ISlamControl() = default;

  /// Begins a run. @p raw_data: store the raw sensor data with it. @p prefix:
  /// the start of the name of the run's folder, empty for the default.
  /// \throws std::runtime_error with the reason if refused.
  virtual void startRun(bool raw_data, const std::string &prefix) = 0;
  /// Ends the run, which is then saved. Nothing to do without one.
  virtual void stopRun() = 0;
  virtual RunStatus runStatus() const = 0;

  /// Asks for a new initialization at @p hint (localization only; the
  /// pipeline refuses it in mapping, through the status). @p has_z false:
  /// the z of the hint is ignored and the pose's current z is used, taken when
  /// the request is applied. The caller has checked @p hint is finite with
  /// sigmas >= 0 (isValidHint()).
  virtual std::optional<std::uint64_t> requestSetPose(const AlignmentHint &hint,
                                                      bool has_z) = 0;

  /// Asks for a switch to @p mode (SlamPipeline::setMode()); asking for the
  /// mode the pipeline is in is a no-op.
  virtual std::optional<std::uint64_t> requestSetMode(SlamMode mode) = 0;

  /// Why requestSetMode() can never succeed with this configuration (the IMU
  /// or the LiDAR is off), or nullopt. Constant for the life of the control;
  /// the server answers FAILED_PRECONDITION with it instead of queuing.
  virtual std::optional<std::string> modeSwitchUnavailable() const {
    return std::nullopt;
  }
};

} // namespace mslam
