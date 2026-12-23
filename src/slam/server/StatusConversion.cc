#include "mslam/slam/server/StatusConversion.hh"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace mslam {

namespace {

/// Milliseconds for the wire: -1 when empty, saturated at the int32 maximum.
int32_t ageMs(const std::optional<std::chrono::milliseconds> &age) {
  if (!age) {
    return -1;
  }
  return static_cast<int32_t>(
      std::min<int64_t>(age->count(), std::numeric_limits<int32_t>::max()));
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

void fill(sensors::GroupConfidence *out, const ConfidenceGroup &group) {
  out->set_name(group.name);
  out->set_residuals(group.residuals);
  out->set_share(group.share);
  out->set_pose_share(group.pose_share);
  out->set_redundancy(group.redundancy);
  out->set_consistency(group.consistency);
  addValues(out->mutable_translation_information(),
            group.translation_information.data(), 3);
  addColumns(out->mutable_translation_directions(),
             group.translation_directions);
  addValues(out->mutable_rotation_information(),
            group.rotation_information.data(), 3);
  addColumns(out->mutable_rotation_directions(), group.rotation_directions);
}

} // namespace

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

sensors::SlamMode toGRPC(SlamMode mode) {
  return mode == SlamMode::Localization ? sensors::SLAM_MODE_LOCALIZATION
                                        : sensors::SLAM_MODE_MAPPING;
}

std::optional<SlamMode> fromGRPC(sensors::SlamMode mode) {
  switch (mode) {
  case sensors::SLAM_MODE_MAPPING:
    return SlamMode::Mapping;
  case sensors::SLAM_MODE_LOCALIZATION:
    return SlamMode::Localization;
  default:
    return std::nullopt;
  }
}

sensors::SlamStrategy toGRPC(SlamStrategy strategy) {
  return strategy == SlamStrategy::PoseGraph ? sensors::SLAM_STRATEGY_POSE_GRAPH
                                             : sensors::SLAM_STRATEGY_ODOMETRY;
}

sensors::LocalizationState wireState(const LocalizationStatus &status) {
  return status.mode == SlamMode::Localization
             ? toGRPC(status.state)
             : sensors::LOCALIZATION_STATE_UNKNOWN;
}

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

void fill(sensors::RequestOutcome *out, const RequestOutcome &outcome) {
  out->set_request_id(outcome.id);
  out->set_kind(toGRPC(outcome.kind));
  out->set_result(outcome.id == 0 ? sensors::REQUEST_RESULT_NONE
                                  : toGRPC(outcome.result));
  out->set_reason(outcome.reason);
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
  for (const ConfidenceGroup &group : c.groups) {
    fill(out->add_groups(), group);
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
  out->set_state(wireState(status));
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

void fill(sensors::SlamStatus *out, const SensorStatus &status) {
  out->set_sensor_link(toGRPC(status.link));
  out->set_sensor_address(status.address);
  out->set_scan_age_ms(ageMs(status.scan_age));
  out->set_imu_age_ms(ageMs(status.imu_age));
}

void fill(sensors::CameraStatus *out, const CameraStatus &status) {
  out->set_feed(toGRPC(status.feed));
  out->set_frame_age_ms(ageMs(status.frame_age));
  out->set_frames_received(status.frames_received);
  out->set_frames_lost(status.frames_lost);
  out->set_rate_hz(status.rate_hz);
  out->set_width(status.width);
  out->set_height(status.height);
}

void fill(sensors::SlamStatus *out, const GraphStatus &status) {
  out->set_strategy(toGRPC(status.strategy));
  out->set_graph_version(status.graph_version);
  out->set_keyframes(static_cast<uint32_t>(status.keyframes));
  out->set_loop_closures(static_cast<uint32_t>(status.loop_closures));
}

} // namespace mslam
