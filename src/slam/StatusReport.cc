#include "mslam/slam/StatusReport.hh"

namespace mslam {

void describeLocalization(const Localizer *localizer,
                          const RegistrationFit &tracking_fit,
                          std::uint64_t episode_request_id,
                          LocalizationStatus &status) {
  status.mode =
      localizer != nullptr ? SlamMode::Localization : SlamMode::Mapping;
  status.episode_request_id = episode_request_id;
  status.has_alignment = false;
  status.has_tracking_fit = false;
  status.map_points = 0;
  status.map_voxels = 0;
  status.attempts = 0;
  status.lost_scans = 0;
  status.lost_runs = 0;
  status.longest_lost_run = 0;
  status.state = LocalizationState::Initializing;
  if (localizer == nullptr) {
    return;
  }
  status.state = localizer->state();
  if (const auto &alignment = localizer->lastAlignment()) {
    status.has_alignment = true;
    status.alignment_reason = alignment->reason;
    status.alignment_matched_fraction = alignment->fit.matchedFraction();
    status.alignment_rms_m = alignment->fit.rms_m;
    status.alignment_uniqueness = alignment->uniqueness;
    status.translation_information = alignment->translation_information;
    status.rotation_information = alignment->rotation_information;
  }
  if (tracking_fit.valid) {
    status.has_tracking_fit = true;
    status.tracking_matched_fraction = tracking_fit.matchedFraction();
    status.tracking_rms_m = tracking_fit.rms_m;
  }
  const auto &map = localizer->map().statistics();
  status.map_points = map.points_kept;
  status.map_voxels = map.voxels;
  status.attempts = localizer->attempts();
  const LocalizerCounters &counters = localizer->counters();
  status.lost_scans = counters.lost_scans;
  status.lost_runs = counters.lost_runs;
  status.longest_lost_run = counters.longest_lost_run;
}

void recordRequest(const RequestOutcome &outcome, LocalizationStatus &status) {
  status.last_request = outcome;
  auto &recent = status.recent_requests;
  if (recent.size() >= LocalizationStatus::kRecentRequests) {
    recent.erase(recent.begin());
  }
  recent.push_back(outcome);
}

} // namespace mslam
