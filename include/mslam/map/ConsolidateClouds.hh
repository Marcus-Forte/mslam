#pragma once

#include "mslam/common/Points.hh"

#include <cstddef>
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace mslam {

/**
 * @brief Merges runs of small clouds, in order, into clouds of at most
 * @p max_points points.
 *
 * The points keep their order. Empty and null clouds drop out. A cloud that
 * ends up alone in its run (also one larger than @p max_points) is passed on as
 * the same object, without a copy.
 */
inline std::vector<std::shared_ptr<const PointCloud>>
consolidateClouds(std::span<const std::shared_ptr<const PointCloud>> clouds,
                  std::size_t max_points) {
  std::vector<std::shared_ptr<const PointCloud>> out;
  std::vector<std::shared_ptr<const PointCloud>> run;
  std::size_t run_points = 0;
  const auto flush = [&] {
    if (run.size() == 1) {
      out.push_back(std::move(run.front()));
    } else if (run.size() > 1) {
      auto merged = std::make_shared<PointCloud>();
      merged->reserve(run_points);
      for (const auto &cloud : run) {
        merged->insert(merged->end(), cloud->begin(), cloud->end());
      }
      out.push_back(std::move(merged));
    }
    run.clear();
    run_points = 0;
  };
  for (const auto &cloud : clouds) {
    if (!cloud || cloud->empty()) {
      continue;
    }
    if (run_points + cloud->size() > max_points) {
      flush();
    }
    run.push_back(cloud);
    run_points += cloud->size();
  }
  flush();
  return out;
}

} // namespace mslam
