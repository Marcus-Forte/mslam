#include "mslam/slam/SlamServer.hh"

#include "camera_service.hh"
#include "mslam/slam/CameraRelay.hh"
#include "mslam/slam/Conversion.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>

namespace {

constexpr char g_default_slam_server_address[] = "0.0.0.0:50052";
constexpr int g_max_grpc_message_size = 64 * 1024 * 1024;
// How long stop() lets RPCs end by themselves before cancelling them. The
// SLAM streams poll stopping_; a camera stream only ends this way (as in
// msensor's SensorsServer).
constexpr std::chrono::seconds g_shutdown_grace{1};

struct TransformedScanSnapshot {
  std::shared_ptr<const mslam::PointCloud> scan;
  uint64_t version = 0;
};

struct CorrespondenceSnapshot {
  mslam::PointCloud correspondences;
  uint64_t version = 0;
};

struct PoseSnapshot {
  mslam::Pose3D pose;
  uint64_t version = 0;
};

// StreamMap limits. The cap keeps a chunk (16 bytes per point) well under
// gRPC's default 4 MiB client limit.
constexpr uint32_t g_default_points_per_chunk = 65536;
constexpr uint32_t g_max_points_per_chunk = 200000;
// Chunk pointers a stream copies per lock acquisition, so the lock hold time
// does not grow with the backlog.
constexpr size_t g_max_pointers_per_lock = 1024;

// Non-zero and different between processes.
uint64_t initialEpoch() {
  std::random_device device;
  uint64_t epoch = (static_cast<uint64_t>(device()) << 32) ^ device();
  epoch ^= static_cast<uint64_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  return epoch == 0 ? 1 : epoch;
}

} // namespace

namespace mslam {

SlamServer::SlamServer(std::shared_ptr<spdlog::logger> logger,
                       std::string address, std::shared_ptr<CameraRelay> camera)
    : logger_(std::move(logger)),
      address_(address.empty() ? g_default_slam_server_address : address),
      camera_(std::move(camera)),
      camera_service_(std::make_unique<msensor::CameraServiceImpl>(camera_)),
      keyframe_epoch_(initialEpoch()), map_epoch_(initialEpoch()),
      pose_(Pose3D::Zero()) {}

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
  map_increment_cv_.notify_all();
  keyframe_cv_.notify_all();
  transformed_scan_cv_.notify_all();
  correspondences_cv_.notify_all();
  pose_cv_.notify_all();

  server_->Shutdown(std::chrono::system_clock::now() + g_shutdown_grace);
  server_.reset();
}

void SlamServer::updatePose(const Pose3D &pose) {
  std::scoped_lock lock(pose_mutex_);
  pose_ = pose;
  ++pose_version_;
  pose_cv_.notify_all();
}

void SlamServer::updateMapIncrement(PointCloud increment) {
  auto shared_increment =
      std::make_shared<const PointCloud>(std::move(increment));
  std::scoped_lock lock(map_increment_mutex_);
  map_increment_ = shared_increment;
  // Retain every increment so GetMap can serve the full accumulated map even
  // though the registration map is bounded. Storing a shared handle keeps the
  // per-scan cost independent of the map size.
  map_history_.emplace_back(std::move(shared_increment));
  ++map_increment_version_;
  map_increment_cv_.notify_all();
}

void SlamServer::updateMapIncrement(
    std::shared_ptr<const PointCloud> increment) {
  std::scoped_lock lock(map_increment_mutex_);
  map_increment_ = increment;
  map_history_.emplace_back(std::move(increment));
  ++map_increment_version_;
  map_increment_cv_.notify_all();
}

void SlamServer::updateGraphStatus(const GraphStatus &status) {
  std::scoped_lock lock(graph_status_mutex_);
  graph_status_ = status;
}

void SlamServer::updateMode(SlamMode mode) { mode_.store(mode); }

void SlamServer::updateConfidence(const ConfidenceStatus &status) {
  // The copy (it allocates: groups, names) is made outside the lock; only the
  // pointer swap is under it.
  auto snapshot = std::make_shared<const ConfidenceStatus>(status);
  std::scoped_lock lock(graph_status_mutex_);
  confidence_status_.swap(snapshot);
  // The previous snapshot is released after the lock, by `snapshot`'s
  // destructor (or by the last GetStatus still holding it).
}

namespace {

sensors::LocalizationState toGRPC(LocalizationState state) {
  switch (state) {
  case LocalizationState::Initializing:
    return sensors::LOCALIZATION_STATE_INITIALIZING;
  case LocalizationState::Tracking:
    return sensors::LOCALIZATION_STATE_TRACKING;
  case LocalizationState::Lost:
    return sensors::LOCALIZATION_STATE_LOST;
  case LocalizationState::WaitingForPose:
    return sensors::LOCALIZATION_STATE_WAITING_FOR_POSE;
  }
  return sensors::LOCALIZATION_STATE_UNKNOWN;
}

sensors::AlignmentReason toGRPC(AlignmentReason reason) {
  switch (reason) {
  case AlignmentReason::Accepted:
    return sensors::ALIGNMENT_REASON_ACCEPTED;
  case AlignmentReason::TooFewPoints:
    return sensors::ALIGNMENT_REASON_TOO_FEW_POINTS;
  case AlignmentReason::NoGravity:
    return sensors::ALIGNMENT_REASON_NO_GRAVITY;
  case AlignmentReason::SearchTooLarge:
    return sensors::ALIGNMENT_REASON_SEARCH_TOO_LARGE;
  case AlignmentReason::NoConvergence:
    return sensors::ALIGNMENT_REASON_NO_CONVERGENCE;
  case AlignmentReason::TooFewMatches:
    return sensors::ALIGNMENT_REASON_TOO_FEW_MATCHES;
  case AlignmentReason::LowMatchedFraction:
    return sensors::ALIGNMENT_REASON_LOW_MATCHED_FRACTION;
  case AlignmentReason::HighRms:
    return sensors::ALIGNMENT_REASON_HIGH_RMS;
  case AlignmentReason::Ambiguous:
    return sensors::ALIGNMENT_REASON_AMBIGUOUS;
  case AlignmentReason::Degenerate:
    return sensors::ALIGNMENT_REASON_DEGENERATE;
  }
  return sensors::ALIGNMENT_REASON_NONE;
}

sensors::RequestKind toGRPC(RequestKind kind) {
  switch (kind) {
  case RequestKind::SetPose:
    return sensors::REQUEST_KIND_SET_POSE;
  case RequestKind::SetMode:
    return sensors::REQUEST_KIND_SET_MODE;
  case RequestKind::None:
    break;
  }
  return sensors::REQUEST_KIND_NONE;
}

sensors::RequestResult toGRPC(RequestResult result) {
  switch (result) {
  case RequestResult::Applied:
    return sensors::REQUEST_RESULT_APPLIED;
  case RequestResult::NoOp:
    return sensors::REQUEST_RESULT_NO_OP;
  case RequestResult::Refused:
    return sensors::REQUEST_RESULT_REFUSED;
  case RequestResult::Superseded:
    return sensors::REQUEST_RESULT_SUPERSEDED;
  }
  return sensors::REQUEST_RESULT_NONE;
}

/// A request that has not ended yet (id 0) is "none", whatever its default
/// result field says.
void fill(sensors::RequestOutcome *out, const RequestOutcome &outcome) {
  out->set_request_id(outcome.id);
  out->set_kind(toGRPC(outcome.kind));
  out->set_result(outcome.id == 0 ? sensors::REQUEST_RESULT_NONE
                                  : toGRPC(outcome.result));
  out->set_reason(outcome.reason);
}

void addValues(google::protobuf::RepeatedField<double> *out,
               const double *values, int count) {
  out->Reserve(count);
  for (int i = 0; i < count; ++i) {
    out->Add(values[i]);
  }
}

/// Row-major, as the proto says (Eigen stores column-major).
void addRowMajor(google::protobuf::RepeatedField<double> *out,
                 const Eigen::Matrix<double, 6, 6> &matrix) {
  const Eigen::Matrix<double, 6, 6, Eigen::RowMajor> row_major = matrix;
  addValues(out, row_major.data(), 36);
}

/// The columns of @p directions one after the other.
void addColumns(google::protobuf::RepeatedField<double> *out,
                const Eigen::Matrix3d &directions) {
  addValues(out, directions.data(), 9); // column-major: column 0 first
}

void fill(sensors::ScanConfidence *out, const ScanConfidenceStatus &status) {
  const RegistrationConfidence &c = status.confidence;
  out->set_scan(status.scan);
  out->set_stamp_ns(status.stamp_ns);
  out->set_valid(c.valid);
  if (!c.valid) {
    return;
  }
  out->set_degenerate(c.degenerate);
  out->set_sigma_position_m(c.sigma_translation_max);
  addValues(out->mutable_sigma_position_axis(), c.sigma_translation_axis.data(),
            3);
  out->set_sigma_rotation_rad(c.sigma_rotation_max);
  addValues(out->mutable_sigma_rotation_axis(), c.sigma_rotation_axis.data(),
            3);
  out->set_sigma0_m(c.sigma0());
  out->mutable_groups()->Reserve(static_cast<int>(c.groups.size()));
  for (const ConfidenceGroup &g : c.groups) {
    sensors::GroupConfidence *group = out->add_groups();
    group->set_name(g.name);
    group->set_residuals(g.residuals);
    group->set_share(g.share);
    group->set_pose_share(g.pose_share);
    group->set_redundancy(g.redundancy);
    group->set_consistency(g.consistency);
    addValues(group->mutable_translation_information(),
              g.translation_information.data(), 3);
    addColumns(group->mutable_translation_directions(),
               g.translation_directions);
    addValues(group->mutable_rotation_information(),
              g.rotation_information.data(), 3);
    addColumns(group->mutable_rotation_directions(), g.rotation_directions);
  }
  addValues(out->mutable_translation_information(),
            c.translation_information.data(), 3);
  addColumns(out->mutable_translation_directions(), c.translation_directions);
  addValues(out->mutable_rotation_information(), c.rotation_information.data(),
            3);
  addColumns(out->mutable_rotation_directions(), c.rotation_directions);
  addRowMajor(out->mutable_sensor_covariance(), c.sensor_covariance);
  addRowMajor(out->mutable_pose_covariance(), status.published_pose_covariance);
}

void fill(sensors::ConfidenceWindow *out, const ConfidenceWindow &window) {
  const ConfidenceSummary &s = window.summary;
  out->set_first_scan(window.first_scan);
  out->set_last_scan(window.last_scan);
  out->set_scans(static_cast<uint32_t>(s.scans));
  out->set_valid(static_cast<uint32_t>(s.valid));
  out->set_degenerate(static_cast<uint32_t>(s.degenerate));
  out->set_sigma_position_median_m(1e-3 * s.sigma_t_median_mm);
  out->set_sigma_position_p90_m(1e-3 * s.sigma_t_p90_mm);
  out->set_sigma_position_max_m(1e-3 * s.sigma_t_max_mm);
  out->set_sigma_rotation_median_rad(1e-3 * s.sigma_r_median_mrad);
  out->set_sigma_rotation_p90_rad(1e-3 * s.sigma_r_p90_mrad);
  out->set_sigma_rotation_max_rad(1e-3 * s.sigma_r_max_mrad);
  out->set_sigma0_median_m(1e-3 * s.sigma0_median_mm);
  out->set_translation_localizability_min(s.loc_t_min);
  out->set_translation_localizability_min_scan(s.loc_t_min_scan);
  out->set_rotation_localizability_min(s.loc_r_min);
  out->set_rotation_localizability_min_scan(s.loc_r_min_scan);
  out->mutable_groups()->Reserve(static_cast<int>(s.groups.size()));
  for (const ConfidenceGroupStats &g : s.groups) {
    sensors::GroupWindow *group = out->add_groups();
    group->set_name(g.name);
    group->set_pose_share_median(g.pose_share_median);
    group->set_pose_share_min(g.pose_share_min);
    group->set_consistency_median(g.consistency_median);
  }
  out->set_translation_localizability_gate(s.gates.translation);
  out->set_rotation_localizability_gate(s.gates.rotation);
  out->set_weak_localizability_scans(static_cast<uint32_t>(s.weak_scans));
}

void fill(sensors::LocalizationStatus *out, const LocalizationStatus &status) {
  const bool localizing = status.mode == SlamMode::Localization;
  out->set_state(localizing ? toGRPC(status.state)
                            : sensors::LOCALIZATION_STATE_UNKNOWN);
  out->set_episode_request_id(status.episode_request_id);
  fill(out->mutable_last_request(), status.last_request);
  for (const RequestOutcome &outcome : status.recent_requests) {
    fill(out->add_recent_requests(), outcome);
  }
  if (status.has_alignment) {
    out->set_alignment_reason(toGRPC(status.alignment_reason));
    out->set_alignment_matched_fraction(status.alignment_matched_fraction);
    out->set_alignment_rms_m(status.alignment_rms_m);
    out->set_alignment_uniqueness(status.alignment_uniqueness);
    out->set_alignment_translation_information(status.translation_information);
    out->set_alignment_rotation_information(status.rotation_information);
  }
  out->set_has_tracking_fit(status.has_tracking_fit);
  out->set_tracking_matched_fraction(status.tracking_matched_fraction);
  out->set_tracking_rms_m(status.tracking_rms_m);
  out->set_map_points(status.map_points);
  out->set_map_voxels(status.map_voxels);
  out->set_attempts(static_cast<uint32_t>(status.attempts));
  out->set_lost_scans(status.lost_scans);
  out->set_lost_runs(status.lost_runs);
  out->set_longest_lost_run(status.longest_lost_run);
}

} // namespace

void SlamServer::updateLocalizationStatus(const LocalizationStatus &status) {
  pose_state_.store(status.mode == SlamMode::Localization
                        ? toGRPC(status.state)
                        : sensors::LOCALIZATION_STATE_UNKNOWN);
  std::lock_guard lock(localization_mutex_);
  localization_status_ = status;
}

void SlamServer::updateTransformedScan(PointCloud scan) {
  auto shared_scan = std::make_shared<const PointCloud>(std::move(scan));
  std::scoped_lock lock(transformed_scan_mutex_);
  transformed_scan_ = std::move(shared_scan);
  ++transformed_scan_version_;
  transformed_scan_cv_.notify_all();
}

namespace {

sensors::PoseQuat toPoseQuat(const Eigen::Affine3d &pose) {
  const Eigen::Matrix3d rotation = pose.linear();
  Eigen::Quaterniond q(rotation);
  q.normalize();
  sensors::PoseQuat out;
  out.set_x(pose.translation().x());
  out.set_y(pose.translation().y());
  out.set_z(pose.translation().z());
  out.set_qw(q.w());
  out.set_qx(q.x());
  out.set_qy(q.y());
  out.set_qz(q.z());
  return out;
}

} // namespace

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
  StoredKeyframe stored{std::move(cloud), toPoseQuat(pose)};
  {
    std::scoped_lock lock(keyframe_mutex_);
    if (id != keyframes_.size()) {
      // Ids are consecutive from 0 after each reset; anything else is a bug
      // in the caller, and storing it would break the stream's id contract.
      if (logger_) {
        logger_->error("addKeyframe: id {} but {} keyframes held; ignored", id,
                       keyframes_.size());
      }
      return;
    }
    keyframes_.push_back(std::move(stored));
  }
  keyframe_cv_.notify_all();
}

void SlamServer::updateKeyframePoses(std::uint64_t graph_version,
                                     std::span<const Eigen::Affine3d> poses) {
  auto table = std::make_shared<PoseTable>();
  table->graph_version = graph_version;
  table->poses.reserve(poses.size());
  for (const auto &pose : poses) {
    table->poses.push_back(toPoseQuat(pose));
  }
  {
    std::scoped_lock lock(keyframe_mutex_);
    pose_table_ = std::move(table);
  }
  keyframe_cv_.notify_all();
}

void SlamServer::resetKeyframes() {
  {
    std::scoped_lock lock(keyframe_mutex_);
    keyframes_.clear();
    pose_table_.reset();
    if (++keyframe_epoch_ == 0) {
      keyframe_epoch_ = 1;
    }
  }
  keyframe_cv_.notify_all();
}

void SlamServer::reset() {
  {
    std::shared_ptr<const ConfidenceStatus> released;
    std::scoped_lock lock(graph_status_mutex_);
    confidence_status_.swap(released); // freed after the lock
  }
  resetKeyframes();
  clearMap();
}

void SlamServer::clearMap() {
  {
    std::scoped_lock lock(map_increment_mutex_);
    map_increment_.reset();
    map_history_.clear();
    // O(1): open StreamMap streams see the new epoch the next time they wake.
    if (++map_epoch_ == 0) {
      map_epoch_ = 1;
    }
    ++map_increment_version_;
  }
  map_increment_cv_.notify_all();
  // Pose version bumps come from updatePose(); the transformed scan and
  // correspondences are replaced by the next scan.
}

void SlamServer::updateCorrespondences(const PointCloud &correspondences) {
  std::scoped_lock lock(correspondences_mutex_);
  correspondences_ = correspondences;
  ++correspondences_version_;
  correspondences_cv_.notify_all();
}

std::vector<std::shared_ptr<const PointCloud>>
SlamServer::copyMapHistory() const {
  // Copy the pointer list in bounded slices so the SLAM thread never waits
  // long on the mutex; start over if a reset intervenes.
  std::vector<std::shared_ptr<const PointCloud>> history;
  for (;;) {
    history.clear();
    uint64_t epoch = 0;
    bool complete = false;
    while (!complete) {
      std::scoped_lock lock(map_increment_mutex_);
      if (history.empty()) {
        epoch = map_epoch_;
      } else if (epoch != map_epoch_) {
        break;
      }
      const auto end = std::min(map_history_.size(),
                                history.size() + g_max_pointers_per_lock);
      history.insert(history.end(), map_history_.begin() + history.size(),
                     map_history_.begin() + end);
      complete = end == map_history_.size();
    }
    if (complete) {
      break;
    }
  }
  return history;
}

PointCloud SlamServer::accumulatedMap() const {
  const auto history = copyMapHistory();
  size_t total_points = 0;
  for (const auto &chunk : history) {
    total_points += chunk->size();
  }

  PointCloud full_map;
  full_map.reserve(total_points);
  for (const auto &chunk : history) {
    full_map.insert(full_map.end(), chunk->begin(), chunk->end());
  }
  return full_map;
}

grpc::Status SlamServer::GetMap(grpc::ServerContext *, const sensors::Empty *,
                                sensors::PointCloud3 *response) {
  *response = toGRPC(accumulatedMap());
  return grpc::Status::OK;
}

grpc::Status
SlamServer::StreamMap(grpc::ServerContext *context,
                      const sensors::MapStreamRequest *request,
                      grpc::ServerWriter<sensors::MapStreamChunk> *writer) {
  size_t max_points = request->max_points_per_chunk();
  if (max_points == 0) {
    max_points = g_default_points_per_chunk;
  }
  max_points = std::min<size_t>(max_points, g_max_points_per_chunk);

  // The stream's cursor: `offset` is the first increment not yet sent, and
  // `pending` holds the increments [offset, offset + pending.size()) already
  // copied out of the history (pointers only).
  uint64_t epoch = 0;
  uint64_t offset = 0;
  std::vector<std::shared_ptr<const PointCloud>> pending;

  auto write_empty = [&]() {
    sensors::MapStreamChunk chunk;
    chunk.set_epoch(epoch);
    chunk.set_first_offset(offset);
    chunk.set_next_offset(offset);
    return writer->Write(chunk);
  };

  {
    std::scoped_lock lock(map_increment_mutex_);
    epoch = map_epoch_;
    if (request->epoch() == epoch) {
      offset = std::min<uint64_t>(request->start_offset(), map_history_.size());
    }
  }
  if (!write_empty()) {
    return grpc::Status::OK;
  }

  while (!context->IsCancelled() && !stopping_.load()) {
    bool reset_seen = false;
    {
      std::unique_lock lock(map_increment_mutex_);
      auto available = [&]() {
        return offset + pending.size() < map_history_.size();
      };
      map_increment_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
        return stopping_.load() || map_epoch_ != epoch || !pending.empty() ||
               available();
      });
      if (stopping_.load()) {
        break;
      }
      if (map_epoch_ != epoch) {
        epoch = map_epoch_;
        offset = 0;
        pending.clear();
        reset_seen = true;
      } else {
        // Top up the local queue, at most g_max_pointers_per_lock pointers
        // per acquisition.
        const size_t next = offset + pending.size();
        const size_t count =
            std::min(map_history_.size() - std::min(next, map_history_.size()),
                     g_max_pointers_per_lock -
                         std::min(pending.size(), g_max_pointers_per_lock));
        pending.insert(pending.end(), map_history_.begin() + next,
                       map_history_.begin() + next + count);
      }
    }
    if (reset_seen) {
      // Announce the new epoch at once, before any of its data.
      if (!write_empty()) {
        break;
      }
      continue;
    }
    if (pending.empty()) {
      continue;
    }

    // Concatenate whole increments up to the bound (an oversized one goes
    // alone). Empty increments are absorbed into the range.
    PointCloud points;
    const uint64_t first_offset = offset;
    size_t consumed = 0;
    while (consumed < pending.size()) {
      const auto &increment = *pending[consumed];
      if (!points.empty() && points.size() + increment.size() > max_points) {
        break;
      }
      points.insert(points.end(), increment.begin(), increment.end());
      ++consumed;
    }
    pending.erase(pending.begin(),
                  pending.begin() + static_cast<std::ptrdiff_t>(consumed));
    offset += consumed;
    if (points.empty()) {
      continue; // only empty increments: the offset advanced, nothing to send
    }

    sensors::MapStreamChunk chunk;
    chunk.set_epoch(epoch);
    chunk.set_first_offset(first_offset);
    chunk.set_next_offset(offset);
    *chunk.mutable_points() = toGRPC(points);
    if (!writer->Write(chunk)) {
      break;
    }
  }

  return grpc::Status::OK;
}

grpc::Status SlamServer::StreamKeyframes(
    grpc::ServerContext *context, const sensors::KeyframeStreamRequest *request,
    grpc::ServerWriter<sensors::KeyframeStreamMessage> *writer) {
  // The cursor: `offset` is the first keyframe id not yet sent, `pending` the
  // keyframes [offset, offset + pending.size()) already copied out of the
  // list (pointers only). `table` is the pose table last sent and
  // `table_covered` how many poses of it went out.
  uint64_t epoch = 0;
  uint64_t offset = 0;
  std::vector<StoredKeyframe> pending;
  std::shared_ptr<const PoseTable> sent_table;
  uint64_t table_covered = 0;

  auto write_epoch = [&]() {
    sensors::KeyframeStreamMessage message;
    message.mutable_epoch_reset()->set_epoch(epoch);
    return writer->Write(message);
  };

  {
    std::scoped_lock lock(keyframe_mutex_);
    epoch = keyframe_epoch_;
    if (request->epoch() == epoch) {
      offset =
          std::min<uint64_t>(request->next_keyframe_id(), keyframes_.size());
    }
  }
  if (!write_epoch()) {
    return grpc::Status::OK;
  }

  while (!context->IsCancelled() && !stopping_.load()) {
    bool reset_seen = false;
    std::shared_ptr<const PoseTable> table;
    {
      std::unique_lock lock(keyframe_mutex_);
      // Poses are worth sending when the table changed, or when keyframes
      // went out that the (unchanged) table covers but did not reach yet.
      auto table_due = [&]() {
        const uint64_t covered_now =
            pose_table_ ? std::min<uint64_t>(pose_table_->poses.size(), offset)
                        : 0;
        return pose_table_ &&
               (pose_table_ != sent_table || covered_now > table_covered);
      };
      keyframe_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
        return stopping_.load() || keyframe_epoch_ != epoch ||
               !pending.empty() ||
               offset + pending.size() < keyframes_.size() || table_due();
      });
      if (stopping_.load()) {
        break;
      }
      if (keyframe_epoch_ != epoch) {
        epoch = keyframe_epoch_;
        offset = 0;
        pending.clear();
        sent_table.reset();
        table_covered = 0;
        reset_seen = true;
      } else {
        const size_t next = offset + pending.size();
        const size_t count =
            std::min(keyframes_.size() - std::min(next, keyframes_.size()),
                     g_max_pointers_per_lock -
                         std::min(pending.size(), g_max_pointers_per_lock));
        pending.insert(pending.end(), keyframes_.begin() + next,
                       keyframes_.begin() + next + count);
        if (pending.empty() && table_due()) {
          table = pose_table_;
        }
      }
    }
    if (reset_seen) {
      // Announce the new epoch at once, before any of its data.
      if (!write_epoch()) {
        break;
      }
      continue;
    }

    if (!pending.empty()) {
      // One keyframe per message: a cloud can be large. The conversion and the
      // write happen outside the lock.
      const StoredKeyframe &front = pending.front();
      sensors::KeyframeStreamMessage message;
      auto *added = message.mutable_added();
      added->set_epoch(epoch);
      added->set_id(offset);
      *added->mutable_pose() = front.pose;
      if (front.cloud) {
        *added->mutable_cloud() = toGRPC(*front.cloud);
      }
      pending.erase(pending.begin());
      ++offset;
      if (!writer->Write(message)) {
        break;
      }
      continue;
    }

    if (table) {
      const uint64_t covered = std::min<uint64_t>(table->poses.size(), offset);
      sensors::KeyframeStreamMessage message;
      auto *poses = message.mutable_poses();
      poses->set_epoch(epoch);
      poses->set_graph_version(table->graph_version);
      for (uint64_t id = 0; id < covered; ++id) {
        auto *entry = poses->add_poses();
        entry->set_id(id);
        *entry->mutable_pose() = table->poses[id];
      }
      sent_table = table;
      table_covered = covered;
      if (!writer->Write(message)) {
        break;
      }
    }
  }

  return grpc::Status::OK;
}

grpc::Status
SlamServer::GetMapIncrements(grpc::ServerContext *context,
                             const sensors::Empty *,
                             grpc::ServerWriter<sensors::PointCloud3> *writer) {
  uint64_t last_version = 0;
  while (!context->IsCancelled() && !stopping_.load()) {
    std::shared_ptr<const PointCloud> snapshot;
    {
      std::unique_lock lock(map_increment_mutex_);
      map_increment_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
        return stopping_.load() || map_increment_version_ != last_version;
      });
      if (stopping_.load()) {
        break;
      }
      if (map_increment_version_ == last_version) {
        continue;
      }

      snapshot = map_increment_;
      last_version = map_increment_version_;
    }
    if (!snapshot) {
      continue;
    }

    auto response = toGRPC(*snapshot);
    if (!writer->Write(response)) {
      break;
    }
  }

  return grpc::Status::OK;
}

grpc::Status SlamServer::GetTransformedScan(
    grpc::ServerContext *context, const sensors::Empty *,
    grpc::ServerWriter<sensors::PointCloud3> *writer) {
  uint64_t last_version = 0;
  while (!context->IsCancelled() && !stopping_.load()) {
    TransformedScanSnapshot snapshot;
    {
      std::unique_lock lock(transformed_scan_mutex_);
      transformed_scan_cv_.wait_for(
          lock, std::chrono::milliseconds(100), [&]() {
            return stopping_.load() ||
                   transformed_scan_version_ != last_version;
          });
      if (stopping_.load()) {
        break;
      }
      if (transformed_scan_version_ == last_version) {
        continue;
      }

      snapshot.scan = transformed_scan_;
      snapshot.version = transformed_scan_version_;
    }

    last_version = snapshot.version;
    auto response = toGRPC(*snapshot.scan);
    if (!writer->Write(response)) {
      break;
    }
  }

  return grpc::Status::OK;
}

grpc::Status SlamServer::GetCorrespondences(
    grpc::ServerContext *context, const sensors::Empty *,
    grpc::ServerWriter<sensors::PointCloud3> *writer) {
  uint64_t last_version = 0;
  while (!context->IsCancelled() && !stopping_.load()) {
    CorrespondenceSnapshot snapshot;
    {
      std::unique_lock lock(correspondences_mutex_);
      correspondences_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
        return stopping_.load() || correspondences_version_ != last_version;
      });
      if (stopping_.load()) {
        break;
      }
      if (correspondences_version_ == last_version) {
        continue;
      }

      snapshot.correspondences = correspondences_;
      snapshot.version = correspondences_version_;
    }

    last_version = snapshot.version;
    auto response = toGRPC(snapshot.correspondences);
    if (!writer->Write(response)) {
      break;
    }
  }

  return grpc::Status::OK;
}

grpc::Status SlamServer::GetPose(grpc::ServerContext *context,
                                 const sensors::Empty *,
                                 grpc::ServerWriter<sensors::Pose3D> *writer) {
  uint64_t last_version = 0;
  while (!context->IsCancelled() && !stopping_.load()) {
    PoseSnapshot snapshot;
    {
      std::unique_lock lock(pose_mutex_);
      pose_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
        return stopping_.load() || pose_version_ != last_version;
      });
      if (stopping_.load()) {
        break;
      }
      if (pose_version_ == last_version) {
        continue;
      }

      snapshot.pose = pose_;
      snapshot.version = pose_version_;
    }

    last_version = snapshot.version;
    auto response = toGRPC(snapshot.pose);
    const SlamMode mode = mode_.load();
    response.set_mode(mode == SlamMode::Localization
                          ? sensors::SLAM_MODE_LOCALIZATION
                          : sensors::SLAM_MODE_MAPPING);
    response.set_localization_state(mode == SlamMode::Localization
                                        ? pose_state_.load()
                                        : sensors::LOCALIZATION_STATE_UNKNOWN);
    if (!writer->Write(response)) {
      break;
    }
  }

  return grpc::Status::OK;
}

void SlamServer::setControl(ISlamControl *control) { control_.store(control); }

void SlamServer::setSensorStatus(std::shared_ptr<const ISensorStatus> source) {
  std::lock_guard lock(sensor_status_mutex_);
  sensor_status_ = std::move(source);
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

namespace {

sensors::SensorLink toGRPC(SensorLink link) {
  switch (link) {
  case SensorLink::NotApplicable:
    return sensors::SENSOR_LINK_NOT_APPLICABLE;
  case SensorLink::Disconnected:
    return sensors::SENSOR_LINK_DISCONNECTED;
  case SensorLink::ConnectedIdle:
    return sensors::SENSOR_LINK_CONNECTED_IDLE;
  case SensorLink::Streaming:
    return sensors::SENSOR_LINK_STREAMING;
  case SensorLink::Unknown:
    break;
  }
  return sensors::SENSOR_LINK_UNKNOWN;
}

/// Milliseconds for the wire: -1 when empty, saturated at the int32 maximum.
int32_t ageMs(const std::optional<std::chrono::milliseconds> &age) {
  if (!age) {
    return -1;
  }
  return static_cast<int32_t>(
      std::min<int64_t>(age->count(), std::numeric_limits<int32_t>::max()));
}

sensors::CameraFeed toGRPC(CameraFeed feed) {
  switch (feed) {
  case CameraFeed::Unknown:
    return sensors::CAMERA_FEED_UNKNOWN;
  case CameraFeed::Off:
    return sensors::CAMERA_FEED_OFF;
  case CameraFeed::NoFrames:
    return sensors::CAMERA_FEED_NO_FRAMES;
  case CameraFeed::Receiving:
    return sensors::CAMERA_FEED_RECEIVING;
  }
  return sensors::CAMERA_FEED_UNKNOWN;
}

} // namespace

grpc::Status SlamServer::GetStatus(grpc::ServerContext *,
                                   const sensors::Empty *,
                                   sensors::SlamStatus *response) {
  std::shared_ptr<const ISensorStatus> source;
  {
    std::lock_guard lock(sensor_status_mutex_);
    source = sensor_status_;
  }
  const SensorStatus status = source ? source->sensorStatus() : SensorStatus{};
  response->set_sensor_link(toGRPC(status.link));
  response->set_sensor_address(status.address);
  response->set_scan_age_ms(ageMs(status.scan_age));
  response->set_imu_age_ms(ageMs(status.imu_age));
  const CameraStatus camera =
      camera_ ? camera_->cameraStatus() : CameraStatus{.feed = CameraFeed::Off};
  sensors::CameraStatus *camera_out = response->mutable_camera();
  camera_out->set_feed(toGRPC(camera.feed));
  camera_out->set_frame_age_ms(ageMs(camera.frame_age));
  camera_out->set_frames_received(camera.frames_received);
  camera_out->set_frames_lost(camera.frames_lost);
  camera_out->set_rate_hz(camera.rate_hz);
  camera_out->set_width(camera.width);
  camera_out->set_height(camera.height);
  GraphStatus graph;
  std::shared_ptr<const ConfidenceStatus> confidence;
  {
    std::lock_guard lock(graph_status_mutex_);
    graph = graph_status_;
    confidence = confidence_status_; // the pointer only
  }
  // Converted outside the lock, from the immutable snapshot.
  if (confidence && confidence->scan) {
    fill(response->mutable_confidence(), *confidence->scan);
  }
  if (confidence && confidence->window) {
    fill(response->mutable_confidence_window(), *confidence->window);
  }
  response->set_mode(mode_.load() == SlamMode::Localization
                         ? sensors::SLAM_MODE_LOCALIZATION
                         : sensors::SLAM_MODE_MAPPING);
  response->set_strategy(graph.strategy == SlamStrategy::PoseGraph
                             ? sensors::SLAM_STRATEGY_POSE_GRAPH
                             : sensors::SLAM_STRATEGY_ODOMETRY);
  response->set_graph_version(graph.graph_version);
  response->set_keyframes(static_cast<uint32_t>(graph.keyframes));
  response->set_loop_closures(static_cast<uint32_t>(graph.loop_closures));
  {
    std::lock_guard lock(localization_mutex_);
    if (localization_status_) {
      fill(response->mutable_localization(), *localization_status_);
    }
  }
  return grpc::Status::OK;
}

namespace {

grpc::Status noControl() {
  return {grpc::StatusCode::UNAVAILABLE,
          "no SLAM loop is attached to the server yet"};
}

bool finite(double value) { return std::isfinite(value); }

} // namespace

grpc::Status SlamServer::SetPose(grpc::ServerContext *,
                                 const sensors::SetPoseRequest *request,
                                 sensors::SetPoseReply *response) {
  auto *control = control_.load();
  if (control == nullptr) {
    return noControl();
  }
  if (!finite(request->x()) || !finite(request->y()) ||
      (request->has_z() && !finite(request->z())) ||
      !finite(request->heading()) || !finite(request->position_sigma_m()) ||
      !finite(request->heading_sigma_rad())) {
    return {grpc::StatusCode::INVALID_ARGUMENT,
            "SetPose: every value must be finite"};
  }
  if (request->position_sigma_m() < 0.0 || request->heading_sigma_rad() < 0.0) {
    return {grpc::StatusCode::INVALID_ARGUMENT,
            "SetPose: the sigmas must not be negative"};
  }
  if (mode_.load() != SlamMode::Localization) {
    return {grpc::StatusCode::FAILED_PRECONDITION,
            "SetPose needs the localization mode; the server is mapping "
            "(SetMode first)"};
  }
  AlignmentHint hint;
  hint.pose.x = request->x();
  hint.pose.y = request->y();
  hint.pose.z = request->has_z() ? request->z() : 0.0;
  hint.pose.heading = request->heading();
  hint.position_sigma = request->position_sigma_m();
  hint.heading_sigma = request->heading_sigma_rad();
  response->set_request_id(control->requestSetPose(hint, request->has_z()));
  return grpc::Status::OK;
}

grpc::Status SlamServer::SetMode(grpc::ServerContext *,
                                 const sensors::SetModeRequest *request,
                                 sensors::SetModeReply *response) {
  auto *control = control_.load();
  if (control == nullptr) {
    return noControl();
  }
  SlamMode mode;
  switch (request->mode()) {
  case sensors::SLAM_MODE_MAPPING:
    mode = SlamMode::Mapping;
    break;
  case sensors::SLAM_MODE_LOCALIZATION:
    mode = SlamMode::Localization;
    break;
  default:
    return {grpc::StatusCode::INVALID_ARGUMENT, "SetMode: unknown mode"};
  }
  if (const auto reason = control->modeSwitchUnavailable()) {
    return {grpc::StatusCode::FAILED_PRECONDITION, "SetMode: " + *reason};
  }
  response->set_request_id(control->requestSetMode(mode));
  return grpc::Status::OK;
}

} // namespace mslam
