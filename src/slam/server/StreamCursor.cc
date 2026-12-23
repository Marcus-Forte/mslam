#include "mslam/slam/server/StreamCursor.hh"

#include <chrono>
#include <random>

namespace mslam {

std::uint64_t initialEpoch() {
  std::random_device device;
  std::uint64_t epoch = (static_cast<std::uint64_t>(device()) << 32) ^ device();
  epoch ^= static_cast<std::uint64_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  return epoch == 0 ? 1 : epoch;
}

} // namespace mslam
