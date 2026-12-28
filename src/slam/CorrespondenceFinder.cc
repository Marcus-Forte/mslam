#include "mslam/slam/CorrespondenceFinder.hh"
#include <chrono>
#include <utility>

namespace mslam {

namespace {

// Minimum scan points per task; scans shorter than twice this run inline. A
// live scan has about 1000 points after filtering. 64, 128 and 256 measured
// the same on living_room_garden at 4 threads (study:
// docs/engineering_notes.md, "Threads (oneTBB)").
constexpr std::size_t kSearchGrain = 128;

} // namespace

CorrespondenceFinder::CorrespondenceFinder(
    std::shared_ptr<const ParallelExecutor> executor)
    : executor_(std::move(executor)) {}

void CorrespondenceFinder::find(const IMap &map, const PointCloud &scan,
                                float max_correspondence_distance,
                                Correspondences &correspondences) const {
  const auto start = observer_ != nullptr
                         ? std::chrono::steady_clock::now()
                         : std::chrono::steady_clock::time_point{};

  const float max_correspondence_distance_squared =
      max_correspondence_distance * max_correspondence_distance;

  correspondences.clear();
  correspondences.reserve(scan.size());

  // The nearest map point of a scan point; reads only the map.
  const auto nearestTo = [&map](const Point &scan_point) {
    return map.getClosestNeighbor(
        Point(scan_point.x, scan_point.y, scan_point.z));
  };
  const auto keepWithinGate = [&](const Point &scan_point,
                                  const IMap::ClosestNeighbor &nearest) {
    if (nearest.squared_distance >= max_correspondence_distance_squared) {
      return;
    }
    correspondences.push_back({scan_point, nearest});
  };

  if (executor_ == nullptr) {
    for (const Point &scan_point : scan) {
      keepWithinGate(scan_point, nearestTo(scan_point));
    }
  } else {
    // The same search per index, each writing only its own slot; the gate and
    // the compaction then run in scan order, so the output does not depend on
    // the thread count.
    nearest_.resize(scan.size());
    executor_->forRange(scan.size(), kSearchGrain,
                        [&](std::size_t begin, std::size_t end) {
                          for (std::size_t i = begin; i < end; ++i) {
                            nearest_[i] = nearestTo(scan[i]);
                          }
                        });
    for (std::size_t i = 0; i < scan.size(); ++i) {
      keepWithinGate(scan[i], nearest_[i]);
    }
  }

  if (observer_ != nullptr) {
    const auto elapsed = std::chrono::steady_clock::now() - start;
    observer_->onCorrespondenceSearch(
        {.scan_size = scan.size(),
         .correspondence_count = correspondences.size(),
         .max_correspondence_distance = max_correspondence_distance,
         .elapsed =
             std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed)});
  }
}

} // namespace mslam
