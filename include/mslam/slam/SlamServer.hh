#pragma once

#include "mslam/common/Points.hh"
#include "mslam/common/State.hh"
#include "mslam/slam/SensorStatus.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/server/KeyframeStream.hh"
#include "mslam/slam/server/LatestValue.hh"
#include "mslam/slam/server/MapStream.hh"
#include "slam.grpc.pb.h"
#include <atomic>
#include <grpcpp/grpcpp.h>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <string>

namespace msensor {
class CameraServiceImpl;
}

namespace mslam {

class CameraRelay;

/// gRPC front end: streams the SLAM output (as the pipeline's ISlamOutput) to
/// clients and forwards their start / stop / reset requests to an
/// ISlamControl. The same port serves sensors.CameraService with the frames of
/// the camera relay, on a path that shares nothing with the SLAM thread.
class SlamServer : public sensors::SlamService::Service, public ISlamOutput {
public:
  /// `camera` is the source of the camera stream and of GetStatus.camera;
  /// null: the stream answers UNAVAILABLE "Camera not available" and the
  /// status says off.
  explicit SlamServer(std::shared_ptr<spdlog::logger> logger,
                      std::string address = {},
                      std::shared_ptr<CameraRelay> camera = nullptr);
  ~SlamServer();

  SlamServer(const SlamServer &) = delete;
  SlamServer &operator=(const SlamServer &) = delete;

  void start();
  void stop();

  /// The control the Start / Stop / Reset RPCs act on (not owned; must outlive
  /// the server or be cleared with nullptr before it is destroyed).
  void setControl(ISlamControl *control);

  /// Where the GetStatus RPC reads the sensor link from. Shared, so a request
  /// in flight never outlives it; nullptr detaches (GetStatus then reports
  /// SENSOR_LINK_UNKNOWN).
  void setSensorStatus(std::shared_ptr<const ISensorStatus> source);

  // ISlamOutput. Called from the SLAM thread.
  void updatePose(const Pose3D &pose) override;
  void updateMapIncrement(PointCloud increment) override;
  /// Keeps the pointer: O(1) on the SLAM thread whatever the cloud's size.
  void updateMapIncrement(std::shared_ptr<const PointCloud> increment) override;
  void updateGraphStatus(const GraphStatus &status) override;
  /// Thread-safe: GetStatus reports it. Not reset by reset().
  void updateMode(SlamMode mode) override;
  /// Thread-safe: GetStatus reports it, and the poses are stamped with its
  /// state. Not reset by reset() (the pipeline publishes a fresh one).
  void updateLocalizationStatus(const LocalizationStatus &status) override;
  /// Thread-safe: GetStatus reports it (SlamStatus.confidence and
  /// confidence_window). The status is copied into an immutable shared
  /// snapshot outside the status lock; under it only the pointer is swapped
  /// (GetStatus copies the pointer and converts outside). Cleared by reset().
  void updateConfidence(const ConfidenceStatus &status) override;
  void updateTransformedScan(PointCloud scan) override;
  /// Full reset: drops the map (see clearMap()) and the keyframes, and starts
  /// a new keyframe epoch (open StreamKeyframes streams announce it).
  void reset() override;
  /// Drops the accumulated map history and the latest increment, and starts a
  /// new map epoch (open StreamMap streams announce it). The keyframes stay.
  void clearMap() override;
  /// A new keyframe epoch (open StreamKeyframes streams announce it): drops
  /// the keyframes and the pose table, and keeps the point map and the map
  /// epoch (open StreamMap streams see no change).
  void resetKeyframes() override;
  /// O(1): the pointer is kept in the keyframe list.
  void addKeyframe(std::uint64_t id, const Eigen::Affine3d &pose,
                   std::shared_ptr<const PointCloud> cloud) override;
  /// The pose table is converted outside the lock and published by swapping a
  /// pointer. Streams send the latest table, skipping intermediate ones.
  void updateKeyframePoses(std::uint64_t graph_version,
                           std::span<const Eigen::Affine3d> poses) override;

  /// The accumulated map: every published increment since the last reset,
  /// concatenated in order (what GetMap serves, without the gRPC message
  /// limit). Callable from any thread; the SLAM thread is never held for long
  /// (MapStream::accumulated()).
  PointCloud accumulatedMap() const;

private:
  grpc::Status GetMap(grpc::ServerContext *, const sensors::Empty *,
                      sensors::PointCloud3 *response) override;

  grpc::Status
  GetMapIncrements(grpc::ServerContext *context, const sensors::Empty *,
                   grpc::ServerWriter<sensors::PointCloud3> *writer) override;

  grpc::Status
  StreamMap(grpc::ServerContext *context,
            const sensors::MapStreamRequest *request,
            grpc::ServerWriter<sensors::MapStreamChunk> *writer) override;

  grpc::Status StreamKeyframes(
      grpc::ServerContext *context,
      const sensors::KeyframeStreamRequest *request,
      grpc::ServerWriter<sensors::KeyframeStreamMessage> *writer) override;

  grpc::Status
  GetTransformedScan(grpc::ServerContext *context, const sensors::Empty *,
                     grpc::ServerWriter<sensors::PointCloud3> *writer) override;

  grpc::Status GetPose(grpc::ServerContext *context, const sensors::Empty *,
                       grpc::ServerWriter<sensors::Pose3D> *writer) override;

  grpc::Status Stop(grpc::ServerContext *, const sensors::Empty *,
                    sensors::Empty *response) override;

  grpc::Status Start(grpc::ServerContext *, const sensors::Empty *,
                     sensors::Empty *response) override;

  grpc::Status Reset(grpc::ServerContext *, const sensors::Empty *,
                     sensors::Empty *response) override;

  grpc::Status GetStatus(grpc::ServerContext *, const sensors::Empty *,
                         sensors::SlamStatus *response) override;

  /// The checks of the call are listed at the rpc in slam.proto: UNAVAILABLE
  /// (no control), INVALID_ARGUMENT, FAILED_PRECONDITION, in that order; the
  /// request is queued only when all pass.
  grpc::Status SetPose(grpc::ServerContext *, const sensors::SetPoseRequest *,
                       sensors::SetPoseReply *response) override;

  grpc::Status SetMode(grpc::ServerContext *, const sensors::SetModeRequest *,
                       sensors::SetModeReply *response) override;

  // The parts of GetStatus, one lock at a time.
  void fillSensorAndCamera(sensors::SlamStatus &response) const;
  void fillGraphAndConfidence(sensors::SlamStatus &response) const;
  /// The mode, and the localization status once one was published.
  void fillLocalization(sensors::SlamStatus &response) const;

  /// The message of @p pose, stamped with the current mode and state.
  sensors::Pose3D poseMessage(const Pose3D &pose) const;

  std::shared_ptr<spdlog::logger> logger_;
  std::string address_;
  // Both outlive server_, whose camera streams refer to them.
  const std::shared_ptr<CameraRelay> camera_;
  const std::unique_ptr<msensor::CameraServiceImpl> camera_service_;
  std::unique_ptr<grpc::Server> server_;
  std::atomic<bool> stopping_{false};
  std::atomic<ISlamControl *> control_{nullptr};
  mutable std::mutex sensor_status_mutex_;
  std::shared_ptr<const ISensorStatus> sensor_status_;

  // What the streams serve. Each owns its lock.
  MapStream map_;            // StreamMap and GetMap
  KeyframeStream keyframes_; // StreamKeyframes
  // The latest increment is the same object as the newest one in map_; null
  // after clearMap().
  LatestValue<std::shared_ptr<const PointCloud>> map_increment_;
  LatestValue<std::shared_ptr<const PointCloud>> transformed_scan_;
  LatestValue<Pose3D> pose_;

  // The status lock: the graph status and the confidence.
  mutable std::mutex graph_status_mutex_;
  GraphStatus graph_status_;
  /// The latest confidence; null until the first one and after reset().
  std::shared_ptr<const ConfidenceStatus> confidence_status_;
  std::atomic<SlamMode> mode_{SlamMode::Mapping};
  // The last localization status; the state the poses are stamped with is
  // kept apart in an atomic so that GetPose never takes the status lock.
  mutable std::mutex localization_mutex_;
  std::optional<LocalizationStatus> localization_status_;
  std::atomic<sensors::LocalizationState> pose_state_{
      sensors::LOCALIZATION_STATE_UNKNOWN};
};

} // namespace mslam