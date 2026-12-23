#pragma once

#include <chrono>

namespace mslam {

/// Adds the wall-clock time of its scope to a stage's total.
class StageTimer {
public:
  /// @param total Must outlive this object.
  explicit StageTimer(std::chrono::nanoseconds &total)
      : total_(total), start_(std::chrono::steady_clock::now()) {}
  ~StageTimer() {
    total_ += std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - start_);
  }

  StageTimer(const StageTimer &) = delete;
  StageTimer &operator=(const StageTimer &) = delete;

private:
  std::chrono::nanoseconds &total_;
  std::chrono::steady_clock::time_point start_;
};

} // namespace mslam
