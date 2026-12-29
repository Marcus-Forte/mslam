#include "mslam/slam/SlamServer.hh"

#include "mslam/slam/CameraRelay.hh"
#include "mslam/slam/Conversion.hh"
#include "mslam/slam/server/StatusConversion.hh"
#include "sensor_services.hh"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {

constexpr char g_default_slam_server_address[] = "0.0.0.0:50052";
constexpr int g_max_grpc_message_size = 64 * 1024 * 1024;
// How long stop() lets RPCs end by themselves before cancelling them. The
// SLAM streams poll stopping_; a camera stream only ends this way (as in
// msensor's SensorsServer).
constexpr std::chrono::seconds g_shutdown_grace{1};

std::shared_ptr<msensor::SensorBus>
makeCameraBus(std::shared_ptr<msensor::ICamera> camera) {
  if (!camera) {
    return nullptr;
  }
  msensor::Sensors sensors;
  sensors.camera = std::move(camera);
  return std::make_shared<msensor::SensorBus>(std::move(sensors));
}

} // namespace

namespace mslam {

SlamServer::SlamServer(std::shared_ptr<spdlog::logger> logger,
                       std::string address, std::shared_ptr<CameraRelay> camera)
    : logger_(std::move(logger)),
      address_(address.empty() ? g_default_slam_server_address : address),
      camera_(std::move(camera)), camera_bus_(makeCameraBus(camera_)),
      camera_service_(std::make_unique<msensor::CameraServiceImpl>(
          camera_bus_, msensor::kDefaultMaxClientsPerStream)) {}

SlamServer::~SlamServer() { stop(); }

void SlamServer::start() {
  if (server_) {
    return;
  }

  stopping_.store(false);

  grpc::ServerBuilder builder;
  builder.SetMaxSendMessageSize(g_max_grpc_message_size);
  builder.SetMaxReceiveMessageSize(g_max_grpc_message_size);
  builder.AddListeningPort(address_, grpc::InsecureServerCredentials());
  builder.RegisterService(static_cast<sensors::SlamService::Service *>(this));
  builder.RegisterService(camera_service_.get());

  server_ = builder.BuildAndStart();
  if (!server_) {
    throw std::runtime_error("Failed to start SLAM gRPC server");
  }

  if (logger_) {
    logger_->info("SLAM gRPC server listening on {}", address_);
  }
}

void SlamServer::stop() {
  if (!server_) {
    return;
  }

  stopping_.store(true);
  map_.wake();
  keyframes_.wake();
  map_increment_.wake();
  transformed_scan_.wake();
  pose_.wake();

  server_->Shutdown(std::chrono::system_clock::now() + g_shutdown_grace);
  server_.reset();
}

std::unique_ptr<msensor::Subscription<msensor::CameraFrame>>
SlamServer::subscribeCamera(std::size_t capacity) {
  if (!camera_bus_) {
    return nullptr;
  }
  return camera_bus_->camera()->subscribe(capacity);
}

void SlamServer::updatePose(const Pose3D &pose) { pose_.publish(pose); }

void SlamServer::updateMapIncrement(PointCloud increment) {
  updateMapIncrement(std::make_shared<const PointCloud>(std::move(increment)));
}

// One object for both streams: a single allocation per scan. History first, so
// that what GetMapIncrements sent is already in GetMap.
void SlamServer::updateMapIncrement(
    std::shared_ptr<const PointCloud> increment) {
  map_.append(increment);
  map_increment_.publish(std::move(increment));
}

void SlamServer::updateGraphStatus(const GraphStatus &status) {
  std::scoped_lock lock(graph_status_mutex_);
  graph_status_ = status;
}

void SlamServer::updateMode(SlamMode mode) { mode_.store(mode); }

void SlamServer::updateTrust(const std::optional<PoseTrust> &trust) {
  std::scoped_lock lock(graph_status_mutex_);
  trust_ = trust;
}

void SlamServer::updateLocalizationStatus(const LocalizationStatus &status) {
  pose_state_.store(wireState(status));
  std::lock_guard lock(localization_mutex_);
  localization_status_ = status;
}

void SlamServer::updateTransformedScan(PointCloud scan) {
  transformed_scan_.publish(
      std::make_shared<const PointCloud>(std::move(scan)));
}

void SlamServer::addKeyframe(std::uint64_t id, const Eigen::Affine3d &pose,
                             std::shared_ptr<const PointCloud> cloud) {
  // One keyframe is one stream message. A point is at most 17 bytes on the wire
  // (three packed floats and a 5-byte varint intensity).
  constexpr std::size_t k_max_bytes_per_point = 17;
  if (cloud && logger_ &&
      cloud->size() * k_max_bytes_per_point >
          static_cast<std::size_t>(g_max_grpc_message_size)) {
    logger_->error("Keyframe {} has {} points: its message can exceed the {} "
                   "byte gRPC limit and the viewer will not receive it",
                   id, cloud->size(), g_max_grpc_message_size);
  }
  const auto held = keyframes_.add(id, pose, std::move(cloud));
  if (held && logger_) {
    // Ids are consecutive from 0 after each reset; anything else is a bug in
    // the caller, and storing it would break the stream's id contract.
    logger_->error("addKeyframe: id {} but {} keyframes held; ignored", id,
                   *held);
  }
}

void SlamServer::updateKeyframePoses(std::uint64_t graph_version,
                                     std::span<const Eigen::Affine3d> poses) {
  keyframes_.setPoses(graph_version, poses);
}

void SlamServer::resetKeyframes() { keyframes_.clear(); }

void SlamServer::reset() {
  updateTrust(std::nullopt);
  resetKeyframes();
  clearMap();
}

void SlamServer::clearMap() {
  map_.clear();
  // Wakes GetMapIncrements with nothing to send. The pose and the transformed
  // scan are replaced by the next scan.
  map_increment_.publish(nullptr);
}

PointCloud SlamServer::accumulatedMap() const { return map_.accumulated(); }

grpc::Status SlamServer::GetMap(grpc::ServerContext *, const sensors::Empty *,
                                sensors::PointCloud3 *response) {
  *response = toGRPC(accumulatedMap());
  return grpc::Status::OK;
}

grpc::Status
SlamServer::StreamMap(grpc::ServerContext *context,
                      const sensors::MapStreamRequest *request,
                      grpc::ServerWriter<sensors::MapStreamChunk> *writer) {
  return map_.serve(*context, *request, *writer, stopping_);
}

grpc::Status SlamServer::StreamKeyframes(
    grpc::ServerContext *context, const sensors::KeyframeStreamRequest *request,
    grpc::ServerWriter<sensors::KeyframeStreamMessage> *writer) {
  return keyframes_.serve(*context, *request, *writer, stopping_);
}

namespace {

/// The message of a published cloud; none for the empty slot clearMap() leaves.
std::optional<sensors::PointCloud3>
cloudMessage(const std::shared_ptr<const PointCloud> &cloud) {
  if (!cloud) {
    return std::nullopt;
  }
  return toGRPC(*cloud);
}

} // namespace

grpc::Status
SlamServer::GetMapIncrements(grpc::ServerContext *context,
                             const sensors::Empty *,
                             grpc::ServerWriter<sensors::PointCloud3> *writer) {
  return streamLatest(*context, *writer, map_increment_, stopping_,
                      cloudMessage);
}

grpc::Status SlamServer::GetTransformedScan(
    grpc::ServerContext *context, const sensors::Empty *,
    grpc::ServerWriter<sensors::PointCloud3> *writer) {
  return streamLatest(*context, *writer, transformed_scan_, stopping_,
                      cloudMessage);
}

sensors::Pose3D SlamServer::poseMessage(const Pose3D &pose) const {
  sensors::Pose3D message = toGRPC(pose);
  const SlamMode mode = mode_.load();
  message.set_mode(toGRPC(mode));
  message.set_localization_state(mode == SlamMode::Localization
                                     ? pose_state_.load()
                                     : sensors::LOCALIZATION_STATE_UNKNOWN);
  return message;
}

grpc::Status SlamServer::GetPose(grpc::ServerContext *context,
                                 const sensors::Empty *,
                                 grpc::ServerWriter<sensors::Pose3D> *writer) {
  return streamLatest(*context, *writer, pose_, stopping_,
                      [this](const Pose3D &pose) { return poseMessage(pose); });
}

void SlamServer::setControl(ISlamControl *control) { control_.store(control); }

void SlamServer::setSensorStatus(std::shared_ptr<const ISensorStatus> source) {
  std::lock_guard lock(sensor_status_mutex_);
  sensor_status_ = std::move(source);
}

void SlamServer::setRunSaving(std::shared_ptr<IRunSaving> saving) {
  const std::lock_guard lock(run_saving_mutex_);
  run_saving_ = std::move(saving);
}

std::shared_ptr<IRunSaving> SlamServer::runSaving() const {
  const std::lock_guard lock(run_saving_mutex_);
  return run_saving_;
}

grpc::Status SlamServer::Stop(grpc::ServerContext *, const sensors::Empty *,
                              sensors::Empty *) {
  if (auto *control = control_.load()) {
    control->stopProcessing();
  }
  return grpc::Status::OK;
}

grpc::Status SlamServer::Start(grpc::ServerContext *, const sensors::Empty *,
                               sensors::Empty *) {
  if (auto *control = control_.load()) {
    control->startProcessing();
  }
  return grpc::Status::OK;
}

// The reset itself, including the map history this server keeps, is carried
// out by the SLAM thread between two scans (it ends in reset() above), so it
// cannot race with a scan being processed.
grpc::Status SlamServer::Reset(grpc::ServerContext *, const sensors::Empty *,
                               sensors::Empty *) {
  if (auto *control = control_.load()) {
    control->requestReset();
  }
  return grpc::Status::OK;
}

grpc::Status SlamServer::SaveRun(grpc::ServerContext *, const sensors::Empty *,
                                 sensors::SaveRunReply *response) {
  const auto saving = runSaving();
  if (!saving) {
    return {grpc::StatusCode::FAILED_PRECONDITION,
            "this server saves no runs: \"runs_folder\" is not set"};
  }
  try {
    response->set_folder(saving->requestSave());
  } catch (const std::exception &error) {
    return {grpc::StatusCode::FAILED_PRECONDITION, error.what()};
  }
  return grpc::Status::OK;
}

void SlamServer::fillSensorAndCamera(sensors::SlamStatus &response) const {
  std::shared_ptr<const ISensorStatus> source;
  {
    std::lock_guard lock(sensor_status_mutex_);
    source = sensor_status_;
  }
  fill(&response, source ? source->sensorStatus() : SensorStatus{});
  fill(response.mutable_camera(), camera_
                                      ? camera_->cameraStatus()
                                      : CameraStatus{.feed = CameraFeed::Off});
}

void SlamServer::fillGraphAndTrust(sensors::SlamStatus &response) const {
  GraphStatus graph;
  std::optional<PoseTrust> trust;
  {
    std::lock_guard lock(graph_status_mutex_);
    graph = graph_status_;
    trust = trust_;
  }
  if (trust) {
    fill(response.mutable_trust(), *trust);
  }
  fill(&response, graph);
}

void SlamServer::fillLocalization(sensors::SlamStatus &response) const {
  response.set_mode(toGRPC(mode_.load()));
  std::lock_guard lock(localization_mutex_);
  if (localization_status_) {
    fill(response.mutable_localization(), *localization_status_);
  }
}

grpc::Status SlamServer::GetStatus(grpc::ServerContext *,
                                   const sensors::Empty *,
                                   sensors::SlamStatus *response) {
  fillSensorAndCamera(*response);
  fillGraphAndTrust(*response);
  fillLocalization(*response);
  if (const auto saving = runSaving()) {
    fill(response->mutable_save(), saving->saveStatus());
  }
  return grpc::Status::OK;
}

namespace {

grpc::Status noControl() {
  return {grpc::StatusCode::UNAVAILABLE,
          "no SLAM loop is attached to the server yet"};
}

/// INVALID_ARGUMENT for values no SetPose may carry, else OK.
grpc::Status checkValues(const sensors::SetPoseRequest &request) {
  const auto finite = [](double value) { return std::isfinite(value); };
  if (!finite(request.x()) || !finite(request.y()) ||
      (request.has_z() && !finite(request.z())) || !finite(request.heading()) ||
      !finite(request.position_sigma_m()) ||
      !finite(request.heading_sigma_rad())) {
    return {grpc::StatusCode::INVALID_ARGUMENT,
            "SetPose: every value must be finite"};
  }
  if (request.position_sigma_m() < 0.0 || request.heading_sigma_rad() < 0.0) {
    return {grpc::StatusCode::INVALID_ARGUMENT,
            "SetPose: the sigmas must not be negative"};
  }
  return grpc::Status::OK;
}

/// The z of the hint is 0 when the request has none: the control is told, and
/// uses the pose's own.
AlignmentHint toHint(const sensors::SetPoseRequest &request) {
  AlignmentHint hint;
  hint.pose.x = request.x();
  hint.pose.y = request.y();
  hint.pose.z = request.has_z() ? request.z() : 0.0;
  hint.pose.heading = request.heading();
  hint.position_sigma = request.position_sigma_m();
  hint.heading_sigma = request.heading_sigma_rad();
  return hint;
}

} // namespace

grpc::Status SlamServer::SetPose(grpc::ServerContext *,
                                 const sensors::SetPoseRequest *request,
                                 sensors::SetPoseReply *response) {
  auto *control = control_.load();
  if (control == nullptr) {
    return noControl();
  }
  if (const grpc::Status values = checkValues(*request); !values.ok()) {
    return values;
  }
  if (mode_.load() != SlamMode::Localization) {
    return {grpc::StatusCode::FAILED_PRECONDITION,
            "SetPose needs the localization mode; the server is mapping "
            "(SetMode first)"};
  }
  response->set_request_id(
      control->requestSetPose(toHint(*request), request->has_z()));
  return grpc::Status::OK;
}

grpc::Status SlamServer::SetMode(grpc::ServerContext *,
                                 const sensors::SetModeRequest *request,
                                 sensors::SetModeReply *response) {
  auto *control = control_.load();
  if (control == nullptr) {
    return noControl();
  }
  const std::optional<SlamMode> mode = fromGRPC(request->mode());
  if (!mode) {
    return {grpc::StatusCode::INVALID_ARGUMENT, "SetMode: unknown mode"};
  }
  if (const auto reason = control->modeSwitchUnavailable()) {
    return {grpc::StatusCode::FAILED_PRECONDITION, "SetMode: " + *reason};
  }
  response->set_request_id(control->requestSetMode(*mode));
  return grpc::Status::OK;
}

} // namespace mslam
