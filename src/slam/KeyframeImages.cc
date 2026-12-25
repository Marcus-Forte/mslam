#include "mslam/slam/KeyframeImages.hh"

#include <algorithm>
#include <tuple>
#include <utility>

namespace mslam {

void KeyframeImages::addScan(const ScanWindow &scan) {
  while (!scans_.empty() && scans_.back().end_ns > scan.end_ns) {
    scans_.pop_back();
  }
  scans_.push_back(scan);
  std::erase_if(waiting_, [this, &scan](const Waiting &waiting) {
    if (waiting.stamp_ns > scan.end_ns) {
      return false;
    }
    place(waiting);
    return true;
  });
}

void KeyframeImages::addFrame(
    std::shared_ptr<const msensor::CameraFrame> frame) {
  ++frames_;
  const auto stamp_ns = static_cast<std::int64_t>(frame->header.timestamp);
  Waiting waiting{stamp_ns, std::move(frame)};
  if (!scans_.empty() && stamp_ns <= scans_.back().end_ns) {
    place(waiting);
    return;
  }
  waiting_.push_back(std::move(waiting));
  if (waiting_.size() > kMaxWaiting) {
    const auto oldest =
        std::ranges::min_element(waiting_, {}, &Waiting::stamp_ns);
    unmatched_.push_back(oldest->stamp_ns);
    waiting_.erase(oldest);
  }
}

void KeyframeImages::place(const Waiting &waiting) {
  const auto scan = std::ranges::lower_bound(scans_, waiting.stamp_ns, {},
                                             &ScanWindow::end_ns);
  if (scan == scans_.end() || waiting.stamp_ns < scan->start_ns) {
    unmatched_.push_back(waiting.stamp_ns);
    return;
  }
  ++inside_;
  if (!scan->keyframe) {
    return;
  }
  if (*scan->keyframe >= chosen_.size()) {
    chosen_.resize(*scan->keyframe + 1);
  }
  Chosen &chosen = chosen_[*scan->keyframe];
  if (!chosen.frame || std::tie(scan->turn_rate, waiting.stamp_ns) <
                           std::tie(chosen.turn_rate, chosen.stamp_ns)) {
    chosen = {scan->turn_rate, waiting.stamp_ns, waiting.frame};
  }
}

std::shared_ptr<const msensor::CameraFrame>
KeyframeImages::image(std::size_t keyframe) const {
  return keyframe < chosen_.size() ? chosen_[keyframe].frame : nullptr;
}

KeyframeImages::Counts KeyframeImages::counts() const {
  Counts counts{.frames = frames_, .inside = inside_, .outside = 0};
  if (scans_.empty()) {
    return counts;
  }
  const std::int64_t from = scans_.front().start_ns - kOutsideMarginNs;
  const std::int64_t to = scans_.back().end_ns + kOutsideMarginNs;
  const auto outside = [from, to](std::int64_t stamp_ns) {
    return stamp_ns < from || stamp_ns > to;
  };
  counts.outside = static_cast<std::size_t>(
      std::ranges::count_if(unmatched_, outside) +
      std::ranges::count_if(waiting_, outside, &Waiting::stamp_ns));
  return counts;
}

void KeyframeImages::clear() { *this = {}; }

} // namespace mslam
