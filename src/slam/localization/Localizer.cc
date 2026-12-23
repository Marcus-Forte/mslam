#include "mslam/slam/localization/Localizer.hh"

#include "mslam/slam/ImuMath.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace mslam {

std::string_view toString(LocalizerOutcome outcome) {
  switch (outcome) {
  case LocalizerOutcome::Collecting:
    return "collecting";
  case LocalizerOutcome::WindowRestarted:
    return "window_restarted";
  case LocalizerOutcome::Rejected:
    return "rejected";
  case LocalizerOutcome::Accepted:
    return "accepted";
  case LocalizerOutcome::GaveUp:
    return "gave_up";
  case LocalizerOutcome::Confirmed:
    return "confirmed";
  case LocalizerOutcome::Ignored:
    return "ignored";
  }
  return "unknown";
}

std::string_view toString(WindowRestart restart) {
  switch (restart) {
  case WindowRestart::Motion:
    return "motion";
  case WindowRestart::ImuGap:
    return "imu_gap";
  case WindowRestart::NoImu:
    return "no_imu";
  }
  return "unknown";
}

std::string_view toString(TrackTransition transition) {
  switch (transition) {
  case TrackTransition::None:
    return "none";
  case TrackTransition::EnteredLost:
    return "entered_lost";
  case TrackTransition::Recovered:
    return "recovered";
  case TrackTransition::TimedOut:
    return "timed_out";
  }
  return "unknown";
}

std::vector<AlignmentHint>
startHints(const LocalizationParameters &parameters) {
  AlignmentHint hint;
  hint.pose = parameters.initial_pose;
  hint.position_sigma = parameters.initial_position_sigma;
  hint.heading_sigma = parameters.initial_heading_sigma;
  return {hint};
}

namespace {

[[noreturn]] void refuse(const std::string &what) {
  throw std::invalid_argument("Localizer: " + what);
}

void validateHints(const std::vector<AlignmentHint> &hints) {
  if (hints.empty()) {
    refuse("the hint list is empty");
  }
  for (const AlignmentHint &hint : hints) {
    if (!isValidHint(hint)) {
      refuse("a hint must be finite with sigmas >= 0");
    }
  }
}

} // namespace

Localizer::Localizer(LocalizationMap map,
                     std::unique_ptr<IInitialAligner> aligner,
                     const LocalizationParameters &parameters,
                     std::vector<AlignmentHint> start_hints,
                     double imu_acceleration_scale,
                     std::shared_ptr<spdlog::logger> logger)
    : map_(std::move(map)), aligner_(std::move(aligner)),
      parameters_(parameters), start_hints_(std::move(start_hints)),
      hints_(start_hints_), imu_scale_(imu_acceleration_scale),
      logger_(std::move(logger)) {
  if (aligner_ == nullptr) {
    refuse("no aligner");
  }
  if (logger_ == nullptr) {
    refuse("no logger");
  }
  if (!map_.holdsMap() || !map_.hasCoarseMap()) {
    refuse("the map needs a fine and a coarse map (LocalizationMapParameters::"
           "coarse)");
  }
  validateHints(start_hints_);
  const auto at_least_one = [](const char *name, unsigned value) {
    if (value < 1) {
      refuse(std::string(name) + " must be >= 1");
    }
  };
  at_least_one("init_scans", parameters_.init_scans);
  at_least_one("init_attempts", parameters_.init_attempts);
  at_least_one("still_motion_samples", parameters_.still_motion_samples);
  at_least_one("lost_scans", parameters_.lost_scans);
  at_least_one("recover_scans", parameters_.recover_scans);
  if (!std::isfinite(imu_scale_) || !(imu_scale_ > 0.0)) {
    refuse("imu_acceleration_scale must be finite and > 0");
  }
  updatePrior();
}

bool Localizer::wantsScan() const {
  return state_ == LocalizationState::Initializing ||
         state_ == LocalizationState::WaitingForPose || first_scan_pending_;
}

Localizer::Verdict
Localizer::checkSamples(std::span<const msensor::IMUData> imu) {
  if (imu.empty()) {
    return Verdict::NoSamples;
  }
  // Work on copies and commit at the end: a failed scan leaves nothing behind
  // (the caller resets all of it), and the sum keeps its order of additions.
  Eigen::Vector3d sum = force_sum_;
  std::size_t count = force_count_;
  std::optional<std::uint64_t> previous = last_sample_ns_;
  unsigned run = moving_run_;
  for (const msensor::IMUData &sample : imu) {
    const std::uint64_t stamp = sample.header.timestamp;
    if (previous &&
        (stamp < *previous || stamp - *previous > kMaxStillImuGapNs)) {
      return Verdict::Gap;
    }
    previous = stamp;

    const Eigen::Vector3d gyro(sample.gx, sample.gy, sample.gz);
    const Eigen::Vector3d force(imu_scale_ * sample.ax, imu_scale_ * sample.ay,
                                imu_scale_ * sample.az);
    // A NaN sample is moving: the comparisons are written to fail on it.
    const bool still = gyro.norm() <= parameters_.still_max_gyro &&
                       std::abs(force.norm() - k_gravity_mps2) <=
                           parameters_.still_max_accel_deviation;
    if (still) {
      run = 0;
    } else if (++run >= parameters_.still_motion_samples) {
      return Verdict::Motion;
    }
    sum += force;
    ++count;
  }
  force_sum_ = sum;
  force_count_ = count;
  last_sample_ns_ = previous;
  moving_run_ = run;
  return Verdict::Still;
}

void Localizer::clearWindow() {
  window_.clear();
  window_stamps_.clear();
  force_sum_.setZero();
  force_count_ = 0;
}

void Localizer::forgetSamples() {
  clearWindow();
  last_sample_ns_.reset();
  moving_run_ = 0;
}

void Localizer::updatePrior() {
  const AlignmentHint &hint = hints_.front();
  Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(hint.pose.heading, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  if (force_count_ > 0) {
    const Eigen::Vector3d mean = force_sum_ / static_cast<double>(force_count_);
    if (const auto tilted =
            rotationFromHeadingAndGravity(hint.pose.heading, mean)) {
      rotation = *tilted;
    }
  }
  prior_ = Eigen::Affine3d::Identity();
  prior_.linear() = rotation;
  prior_.translation() = Eigen::Vector3d(hint.pose.x, hint.pose.y, hint.pose.z);
}

void Localizer::beginEpisode(std::vector<AlignmentHint> hints) {
  // setPose() says the sensor is elsewhere and reset() restarts the estimator:
  // nothing from before is a pose to fall back on. A pending acceptance goes
  // with them (it was never confirmed, so no row was written for it).
  first_scan_pending_ = false;
  pending_stamps_.clear();
  accepted_at_ns_.reset();
  last_good_.reset();
  hints_ = std::move(hints);
  state_ = LocalizationState::Initializing;
  attempts_ = 0;
  forgetSamples();
  streaks_ = {};
  lost_run_scans_ = 0;
  last_scan_tracked_ = false;
  updatePrior();
}

void Localizer::startTracking(const Eigen::Affine3d &pose) {
  beginEpisode(start_hints_);
  state_ = LocalizationState::Tracking;
  estimate_ = pose;
  last_good_ = pose;
  logger_->info("Localizer: tracking from the pose of the mapping session "
                "({:.3f}, {:.3f}, {:.3f})",
                pose.translation().x(), pose.translation().y(),
                pose.translation().z());
}

void Localizer::setPose(const AlignmentHint &hint) {
  if (!isValidHint(hint)) {
    refuse("setPose: the hint must be finite with sigmas >= 0");
  }
  beginEpisode({hint});
  logger_->info("Localizer: new hint ({:.3f}, {:.3f}, {:.3f}) heading {:.3f}, "
                "sigmas {:.3f} m / {:.3f} rad; initializing",
                hint.pose.x, hint.pose.y, hint.pose.z, hint.pose.heading,
                hint.position_sigma, hint.heading_sigma);
}

void Localizer::reset() {
  beginEpisode(start_hints_);
  logger_->info("Localizer: reset; initializing");
}

void Localizer::restart(LocalizerDecision &decision, Verdict verdict) {
  forgetSamples();
  decision.outcome = LocalizerOutcome::WindowRestarted;
  switch (verdict) {
  case Verdict::Motion:
    decision.restart = WindowRestart::Motion;
    break;
  case Verdict::Gap:
    decision.restart = WindowRestart::ImuGap;
    break;
  case Verdict::NoSamples:
  case Verdict::Still:
    decision.restart = WindowRestart::NoImu;
    break;
  }
}

LocalizerDecision Localizer::onScan(std::span<const msensor::IMUData> imu,
                                    const PointCloud &cloud,
                                    std::uint64_t end_ns) {
  LocalizerDecision decision;
  last_scan_tracked_ = false;

  if (state_ == LocalizationState::WaitingForPose) {
    decision.outcome = LocalizerOutcome::Ignored;
    return decision;
  }
  if (first_scan_pending_) {
    return onFirstScanAfterAcceptance(imu);
  }
  if (state_ != LocalizationState::Initializing) {
    throw std::logic_error(
        "Localizer::onScan: a scan of a tracking state goes to onTracked()");
  }

  const Verdict verdict = checkSamples(imu);
  if (verdict != Verdict::Still) {
    restart(decision, verdict);
    ++counters_.restarts;
    updatePrior();
    logger_->info("Localizer: window restarted ({})",
                  toString(decision.restart));
    return decision;
  }

  window_.insert(window_.end(), cloud.begin(), cloud.end());
  window_stamps_.push_back(end_ns);
  if (window_stamps_.size() < parameters_.init_scans) {
    decision.outcome = LocalizerOutcome::Collecting;
    decision.window_scans = static_cast<unsigned>(window_stamps_.size());
    updatePrior();
    return decision;
  }
  return alignWindow(end_ns);
}

LocalizerDecision
Localizer::onFirstScanAfterAcceptance(std::span<const msensor::IMUData> imu) {
  LocalizerDecision decision;
  const Verdict verdict = checkSamples(imu);
  if (verdict != Verdict::Still) {
    discardAcceptance(verdict, decision);
    return decision;
  }
  first_scan_pending_ = false;
  decision.outcome = LocalizerOutcome::Confirmed;
  decision.pose = estimate_; // the accepted pose, until onTracked()
  decision.window_stamps = std::move(pending_stamps_);
  pending_stamps_.clear();
  // The scan's own row is counted by onTracked(), as for any tracked scan.
  return decision;
}

void Localizer::discardAcceptance(Verdict verdict,
                                  LocalizerDecision &decision) {
  // The sensor moved (or the IMU stalled) while the alignment ran: the
  // accepted pose is stale. Not a failed attempt.
  logger_->warn("Localizer: the first scan after the acceptance is not "
                "still ({}); the acceptance is discarded",
                verdict == Verdict::Motion ? "motion"
                : verdict == Verdict::Gap  ? "imu gap"
                                           : "no imu samples");
  // Nothing was written for the acceptance (its rows wait for the
  // confirmation), so there is nothing to retract. Before an acceptance there
  // is no last good pose, so none is back.
  first_scan_pending_ = false;
  pending_stamps_.clear();
  last_good_.reset();
  accepted_at_ns_.reset();
  state_ = LocalizationState::Initializing;
  if (attempts_ > 0) {
    --attempts_;
  }
  streaks_ = {};
  restart(decision, verdict);
  decision.acceptance_discarded = true;
  ++counters_.discarded_acceptances;
  updatePrior();
}

LocalizerDecision Localizer::alignWindow(std::uint64_t end_ns) {
  LocalizerDecision decision;
  ++attempts_;
  ++counters_.windows_aligned;
  decision.attempt = attempts_;
  decision.attempts = parameters_.init_attempts;

  bool every_search_too_large = true;
  const std::optional<std::size_t> accepted =
      alignHints(every_search_too_large);
  decision.reason = last_alignment_->reason;
  updatePrior(); // from this window, before it is dropped

  if (accepted) {
    acceptWindow(*accepted, end_ns, decision);
  } else {
    rejectWindow(every_search_too_large, decision);
  }
  return decision;
}

std::optional<std::size_t> Localizer::alignHints(bool &every_search_too_large) {
  // Every scan of the window brought samples, so the count is above zero.
  const Eigen::Vector3d mean = force_sum_ / static_cast<double>(force_count_);
  every_search_too_large = true;
  for (std::size_t i = 0; i < hints_.size(); ++i) {
    InitialAlignment alignment =
        aligner_->align(map_.map(), map_.coarseMap(), window_, mean, hints_[i]);
    every_search_too_large =
        every_search_too_large &&
        alignment.reason == AlignmentReason::SearchTooLarge;
    const bool ok = alignment.accepted();
    last_alignment_ = std::move(alignment);
    if (ok) {
      return i;
    }
  }
  return std::nullopt;
}

void Localizer::acceptWindow(std::size_t hint_index, std::uint64_t end_ns,
                             LocalizerDecision &decision) {
  decision.outcome = LocalizerOutcome::Accepted;
  decision.hint_index = hint_index;
  decision.pose = last_alignment_->pose;
  decision.reset_stamp_ns = end_ns;
  // The window's rows wait for the confirmation (onScan() of the next scan):
  // the acceptance can still be discarded.
  pending_stamps_ = std::move(window_stamps_);
  window_stamps_.clear();
  state_ = LocalizationState::Tracking;
  first_scan_pending_ = true;
  estimate_ = decision.pose;
  last_good_ = decision.pose;
  accepted_at_ns_ = end_ns;
  streaks_ = {};
  ++counters_.accepted;
  clearWindow();
  logger_->info("Localizer: window {} of {} accepted at hint {} "
                "(matched {:.1f} %, rms {:.4f} m); tracking",
                attempts_, parameters_.init_attempts, hint_index,
                100.0 * last_alignment_->fit.matchedFraction(),
                last_alignment_->fit.rms_m);
}

void Localizer::rejectWindow(bool every_search_too_large,
                             LocalizerDecision &decision) {
  clearWindow();
  if (every_search_too_large || attempts_ >= parameters_.init_attempts) {
    decision.outcome = LocalizerOutcome::GaveUp;
    state_ = LocalizationState::WaitingForPose;
    ++counters_.gave_up;
    logger_->warn(
        "Localizer: window {} of {} rejected ({}){}; waiting for a "
        "pose",
        attempts_, parameters_.init_attempts, toString(decision.reason),
        every_search_too_large ? ", a new window cannot change it" : "");
    return;
  }
  decision.outcome = LocalizerOutcome::Rejected;
  logger_->info("Localizer: window {} of {} rejected ({})", attempts_,
                parameters_.init_attempts, toString(decision.reason));
}

TrackTransition Localizer::onTracked(const RegistrationFit &fit,
                                     const Eigen::Affine3d &estimate,
                                     std::uint64_t end_ns) {
  if (state_ != LocalizationState::Tracking &&
      state_ != LocalizationState::Lost) {
    throw std::logic_error("Localizer::onTracked: not tracking");
  }
  if (first_scan_pending_) {
    throw std::logic_error(
        "Localizer::onTracked: the first scan after the acceptance must go "
        "through onScan() first");
  }
  ++counters_.tracked_scans;
  estimate_ = estimate;

  // No correspondences is bad, whatever the numbers say.
  const bool bad =
      !fit.valid ||
      fit.matchedFraction() < parameters_.lost_min_matched_fraction ||
      fit.rms_m > parameters_.lost_max_rms;
  if (!bad) {
    last_good_ = estimate;
  }

  const TrackTransition transition = state_ == LocalizationState::Tracking
                                         ? followTracking(bad, fit, end_ns)
                                         : followLost(fit, end_ns);

  if (state_ == LocalizationState::Lost) {
    ++lost_run_scans_;
    ++counters_.lost_scans;
    counters_.longest_lost_run =
        std::max(counters_.longest_lost_run, lost_run_scans_);
  }
  last_scan_tracked_ = state_ == LocalizationState::Tracking ||
                       state_ == LocalizationState::Lost;
  return transition;
}

TrackTransition Localizer::followTracking(bool bad, const RegistrationFit &fit,
                                          std::uint64_t end_ns) {
  streaks_.bad = bad ? streaks_.bad + 1 : 0;
  if (streaks_.bad < parameters_.lost_scans) {
    return TrackTransition::None;
  }
  state_ = LocalizationState::Lost;
  lost_since_ns_ = end_ns;
  lost_run_scans_ = 0;
  streaks_.good = 0;
  ++counters_.lost_runs;
  logger_->warn("Localizer: lost after {} bad scans (matched {:.1f} %, "
                "rms {:.4f} m)",
                streaks_.bad, 100.0 * fit.matchedFraction(), fit.rms_m);
  return TrackTransition::EnteredLost;
}

TrackTransition Localizer::followLost(const RegistrationFit &fit,
                                      std::uint64_t end_ns) {
  const bool good =
      fit.valid &&
      fit.matchedFraction() >= parameters_.recover_min_matched_fraction &&
      fit.rms_m <= parameters_.recover_max_rms;
  streaks_.good = good ? streaks_.good + 1 : 0;
  // A recovering scan wins over the timeout.
  if (streaks_.good >= parameters_.recover_scans) {
    state_ = LocalizationState::Tracking;
    streaks_ = {};
    logger_->info("Localizer: recovered after {} Lost scans", lost_run_scans_);
    return TrackTransition::Recovered;
  }
  // Stamps are unsigned: a scan stamped before the one that entered Lost
  // cannot time out.
  if (end_ns > lost_since_ns_ && static_cast<double>(end_ns - lost_since_ns_) >
                                     parameters_.lost_timeout_s * 1e9) {
    state_ = LocalizationState::WaitingForPose;
    logger_->warn("Localizer: lost for more than {} s; waiting for a pose",
                  parameters_.lost_timeout_s);
    return TrackTransition::TimedOut;
  }
  return TrackTransition::None;
}

LocalizerOutput Localizer::output() const {
  LocalizerOutput out;
  out.state = state_;
  switch (state_) {
  case LocalizationState::Initializing:
    out.pose = prior_;
    break;
  case LocalizationState::Tracking:
    out.pose = estimate_;
    out.per_imu_sample = true;
    break;
  case LocalizationState::Lost:
    out.pose = estimate_;
    out.per_imu_sample = true;
    out.lost = true;
    break;
  case LocalizationState::WaitingForPose:
    out.pose = last_good_ ? *last_good_ : prior_;
    break;
  }
  return out;
}

} // namespace mslam
