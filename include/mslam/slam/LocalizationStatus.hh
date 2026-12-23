#pragma once

// What a localization run reports besides its poses
// (docs/localization_history.md, Step 5): the state, the outcome of the control
// requests (SetPose, SetMode) and the fits. Light on purpose (no registration,
// no map, no moptim): the gRPC server (slam_io) includes it through
// SlamOutput.hh.

#include "mslam/config/Options.hh"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

/// Where a localization run is (docs/localization_history.md, "Behaviour").
enum class LocalizationState {
  Initializing,   ///< collecting a still window, aligning it against the map
  Tracking,       ///< registering against the frozen map
  Lost,           ///< tracking goes on, but the fit is poor
  WaitingForPose, ///< gave up; only setPose() or reset() leave it
};

inline constexpr std::string_view toString(LocalizationState state) {
  switch (state) {
  case LocalizationState::Initializing:
    return "initializing";
  case LocalizationState::Tracking:
    return "tracking";
  case LocalizationState::Lost:
    return "lost";
  case LocalizationState::WaitingForPose:
    return "waiting_for_pose";
  }
  return "unknown";
}

/// Why an alignment was or was not accepted, in the order the checks run.
enum class AlignmentReason {
  Accepted,
  TooFewPoints,   ///< the fine-thinned window has fewer than min_matches points
  NoGravity,      ///< the specific force gives no usable orientation
  SearchTooLarge, ///< more candidates than max_candidates
  NoConvergence,  ///< no refinement found a single correspondence
  TooFewMatches,  ///< no result has min_matches matches
  LowMatchedFraction, ///< no result has min_matched_fraction matched
  HighRms,            ///< the best result's RMS is above max_rms
  Ambiguous,          ///< a distinct runner-up fits almost as well
  Degenerate,         ///< the scene does not constrain the pose
};

inline constexpr std::string_view toString(AlignmentReason reason) {
  switch (reason) {
  case AlignmentReason::Accepted:
    return "accepted";
  case AlignmentReason::TooFewPoints:
    return "too_few_points";
  case AlignmentReason::NoGravity:
    return "no_gravity";
  case AlignmentReason::SearchTooLarge:
    return "search_too_large";
  case AlignmentReason::NoConvergence:
    return "no_convergence";
  case AlignmentReason::TooFewMatches:
    return "too_few_matches";
  case AlignmentReason::LowMatchedFraction:
    return "low_matched_fraction";
  case AlignmentReason::HighRms:
    return "high_rms";
  case AlignmentReason::Ambiguous:
    return "ambiguous";
  case AlignmentReason::Degenerate:
    return "degenerate";
  }
  return "unknown";
}

/// What a control request asked for.
enum class RequestKind { None, SetPose, SetMode };

/// How a control request ended. Every request that gets an id ends in exactly
/// one of the four.
enum class RequestResult {
  Applied,    ///< done: the pose hint was taken, the mode switched
  NoOp,       ///< SetMode to the mode the pipeline is already in
  Refused,    ///< nothing changed; RequestOutcome::reason says why
  Superseded, ///< a newer request of the same kind replaced it before it was
              ///< applied; it never ran
};

inline constexpr std::string_view toString(RequestKind kind) {
  switch (kind) {
  case RequestKind::None:
    return "none";
  case RequestKind::SetPose:
    return "set_pose";
  case RequestKind::SetMode:
    return "set_mode";
  }
  return "?";
}

inline constexpr std::string_view toString(RequestResult result) {
  switch (result) {
  case RequestResult::Applied:
    return "applied";
  case RequestResult::NoOp:
    return "no_op";
  case RequestResult::Refused:
    return "refused";
  case RequestResult::Superseded:
    return "superseded";
  }
  return "?";
}

/// The end of one control request. Id 0 is no request (and, as an episode's
/// id, the start hints).
struct RequestOutcome {
  std::uint64_t id = 0;
  RequestKind kind = RequestKind::None;
  RequestResult result = RequestResult::Applied;
  std::string reason; ///< why it was refused; else empty
};

/// A snapshot for the status RPC and the pose stamp, published by the pipeline
/// once per localization scan and at every change (a request's end, a switch,
/// a reset). In mapping only the request fields mean anything.
struct LocalizationStatus {
  /// The most outcomes kept in recent_requests.
  static constexpr std::size_t kRecentRequests = 8;

  SlamMode mode = SlamMode::Mapping;
  /// Meaningful only when mode is Localization.
  LocalizationState state = LocalizationState::Initializing;

  /// The request whose hint the current initialization episode came from; 0
  /// for the start hints (config, command line or default). A SetPose's
  /// alignment outcome is the alignment fields below once this equals its id.
  std::uint64_t episode_request_id = 0;

  /// The latest request to end (id 0: none yet), and the last
  /// kRecentRequests ones, oldest first (so a status poll does not miss a
  /// request that a newer one overtook).
  RequestOutcome last_request;
  std::vector<RequestOutcome> recent_requests;

  /// The last alignment of the last aligned window (the accepted one, or the
  /// last hint's rejection); has_alignment is false before the first window.
  bool has_alignment = false;
  AlignmentReason alignment_reason = AlignmentReason::TooFewPoints;
  double alignment_matched_fraction = 0.0; ///< [0, 1]
  double alignment_rms_m = 0.0;
  double alignment_uniqueness = std::numeric_limits<double>::infinity();
  double translation_information = 0.0;
  double rotation_information = 0.0;

  /// The fit of the last scan registered while Tracking or Lost.
  bool has_tracking_fit = false;
  double tracking_matched_fraction = 0.0;
  double tracking_rms_m = 0.0;

  std::size_t map_points = 0; ///< the frozen map's points and voxels
  std::size_t map_voxels = 0; ///< (0 in mapping)
  std::size_t attempts = 0;   ///< windows aligned since the last hint
  std::size_t lost_scans = 0; ///< scans that ended in Lost, in total
  std::size_t lost_runs = 0;  ///< entries into Lost
  std::size_t longest_lost_run = 0;
};

} // namespace mslam
