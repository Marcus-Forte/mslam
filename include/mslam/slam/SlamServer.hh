#pragma once

#include "mslam/common/Points.hh"
#include "mslam/common/State.hh"
#include "mslam/slam/RunSaving.hh"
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
struct CameraFrame;
class SensorBus;
template <class T> class Subscription;
} // namespace msensor

namespace mslam {

class CameraRelay;

/// gRPC front end: streams the SLAM output (as the pipeline's ISlamOutput) to
/// clients and forwards their start / stop / reset requests to an
/// ISlamControl. The same port serves sensors.CameraService with the frames of
/// the camera relay. Its streams share nothing with the SLAM thread; the one
/// thing shared is the subscription of subscribeCamera(), if the owner takes
/// one.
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

  /// What the SaveRun RPC asks and GetStatus.save reads. Shared, as above;
  /// without it SaveRun is refused and the status has no `save`.
  void setRunSaving(std::shared_ptr<IRunSaving> saving);

  /// A subscription of its own to the camera's frames, holding the newest
  /// @p capacity; null without a camera. Its owner polls it: a mutex held for
  /// O(1), which no viewer's subscription shares.
  std::unique_ptr<msensor::Subscription<msensor::CameraFrame>>
  subscribeCamera(std::size_t capacity);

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
  /// Thread-safe: GetStatus reports it (SlamStatus.trust, absent for
  /// nullopt). Cleared by reset().
  void updateTrust(const std::optional<PoseTrust> &trust) override;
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
  grpc::Status SaveRun(grpc::ServerContext *context,
                       const sensors::Empty *request,
                       sensors::SaveRunReply *response) override;

  grpc::Status GetStatus(grpc::ServerContext *, const sensors::Empty *,
                         sensors::SlamStatus *response) override;

  /// The checks of the call are listed at the rpc in slam.proto: UNAVAILABLE
  /// (no control), INVALID_ARGUMENT, FAILED_PRECONDITION, in that order; the
  /// request is queued only when all pass.
  grpc::Status SetPose(grpc::ServerContext *, const sensors::SetPoseRequest *,
                       sensors::SetPoseReply *response) override;

  grpc::Status SetMode(grpc::ServerContext *, const sensors::SetModeRequest *,
                       sensors::SetModeReply *response) override;

  /// What setRunSaving() set; the RPCs call it outside the lock.
  std::shared_ptr<IRunSaving> runSaving() const;

  // The parts of GetStatus, one lock at a time.
  void fillSensorAndCamera(sensors::SlamStatus &response) const;
  void fillGraphAndTrust(sensors::SlamStatus &response) const;
  /// The mode, and the localization status once one was published.
  void fillLocalization(sensors::SlamStatus &response) const;

  /// The message of @p pose, stamped with the current mode and state.
  sensors::Pose3D poseMessage(const Pose3D &pose) const;

  std::shared_ptr<spdlog::logger> logger_;
  std::string address_;
  // All outlive server_, whose camera streams refer to them.
  const std::shared_ptr<CameraRelay> camera_;
  const std::shared_ptr<msensor::SensorBus> camera_bus_; // null: no camera
  const std::unique_ptr<msensor::CameraServiceImpl> camera_service_;
  std::unique_ptr<grpc::Server> server_;
  std::atomic<bool> stopping_{false};
  std::atomic<ISlamControl *> control_{nullptr};
  mutable std::mutex sensor_status_mutex_;
  std::shared_ptr<const ISensorStatus> sensor_status_;
  mutable std::mutex run_saving_mutex_;
  std::shared_ptr<IRunSaving> run_saving_;

  // What the streams serve. Each owns its lock.
  MapStream map_;            // StreamMap and GetMap
  KeyframeStream keyframes_; // StreamKeyframes
  // The latest increment is the same object as the newest one in map_; null
  // after clearMap().
  LatestValue<std::shared_ptr<const PointCloud>> map_increment_;
  LatestValue<std::shared_ptr<const PointCloud>> transformed_scan_;
  LatestValue<Pose3D> pose_;

  // The status lock: the graph status and the trust.
  mutable std::mutex graph_status_mutex_;
  GraphStatus graph_status_;
  std::optional<PoseTrust> trust_;
  std::atomic<SlamMode> mode_{SlamMode::Mapping};
  // The last localization status; the state the poses are stamped with is
  // kept apart in an atomic so that GetPose never takes the status lock.
  mutable std::mutex localization_mutex_;
  std::optional<LocalizationStatus> localization_status_;
  std::atomic<sensors::LocalizationState> pose_state_{
      sensors::LOCALIZATION_STATE_UNKNOWN};
};

} // namespace mslam