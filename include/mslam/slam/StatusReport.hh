#pragma once

#include "mslam/slam/LocalizationStatus.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"

#include <cstdint>

namespace mslam {

/// Sets the fields of @p status that describe the present: the mode, the
/// episode, and what @p localizer (null in mapping) and the fit of the last
/// scan it tracked say. The request history is left alone.
void describeLocalization(const Localizer *localizer,
                          const RegistrationFit &tracking_fit,
                          std::uint64_t episode_request_id,
                          LocalizationStatus &status);

/// Records how a request ended: `last_request`, and the list of the last
/// LocalizationStatus::kRecentRequests ones.
void recordRequest(const RequestOutcome &outcome, LocalizationStatus &status);

} // namespace mslam
