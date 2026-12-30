#include "mslam/slam/dense/CloudColorizer.hh"

#include "mslam/slam/dense/DepthImage.hh"
#include "mslam/slam/dense/GlobalVoxelFilter.hh"
#include "mslam/slam/dense/JpegImage.hh"

#include "msensor/conversions/camera_conversions.hh"

#include <tsl/robin_map.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace mslam {

namespace {

/// Patches per task of the parallel loop.
constexpr std::size_t k_grain = 4096;
/// Pixels around a surface in which it still hides what is behind it: the
/// calibration may be off by that much.
constexpr float k_edge_margin = 4.0F;

std::string sizeText(unsigned int width, unsigned int height) {
  return std::to_string(width) + "x" + std::to_string(height);
}

} // namespace

CloudColorizer::CloudColorizer(const CameraCalibration &camera,
                               const Trajectory &trajectory,
                               const PointCloud &cloud, float point_spacing,
                               std::span<const std::uint64_t> frame_stamps,
                               unsigned int num_threads)
    : camera_(camera), cloud_(cloud), executor_(num_threads),
      colors_(cloud.size(), kNoColor) {
  if (trajectory.stamp() != TrajectoryStamp::ScanEnd) {
    throw std::invalid_argument(
        "the colours need a TUM trajectory: the CSV has the time of the first "
        "point of a scan, but its poses are those of the last one");
  }
  if (cloud.size() >= kNone) {
    throw std::invalid_argument("too many points to colour");
  }
  stats_.points = cloud.size();
  views_.reserve(frame_stamps.size());
  for (const std::uint64_t stamp_ns : frame_stamps) {
    views_.push_back(CameraView::at(stamp_ns, camera, trajectory));
    stats_.frames_without_pose += views_.back() ? 0 : 1;
  }
  const float patch_size = std::max(kPatchSize, point_spacing);
  makePatches(patch_size);
  chooseFrames(patch_size);
  sortPointsByFrame();
}

void CloudColorizer::makePatches(float size) {
  tsl::robin_map<Voxel3, std::uint32_t> patch_at;
  patch_of_point_.assign(cloud_.size(), kNone);
  for (std::size_t i = 0; i < cloud_.size(); ++i) {
    const auto voxel = voxelOf(cloud_[i], 1.0F / size);
    if (!voxel) {
      continue;
    }
    const auto [patch, is_new] = patch_at.try_emplace(
        *voxel, static_cast<std::uint32_t>(patches_.size()));
    if (is_new) {
      patches_.push_back(cloud_[i]);
    }
    patch_of_point_[i] = patch->second;
  }
}

bool CloudColorizer::isInImage(const ImagePoint &point) const {
  // False for NaN.
  return point.depth >= kMinDepth && point.column >= -0.5F &&
         point.column < static_cast<float>(camera_.width) - 0.5F &&
         point.row >= -0.5F &&
         point.row < static_cast<float>(camera_.height) - 0.5F;
}

void CloudColorizer::chooseFrames(float patch_size) {
  const float focal_length =
      static_cast<float>(std::max(camera_.fx, camera_.fy));
  frame_of_patch_.assign(patches_.size(), kNone);
  std::vector<float> least_error(patches_.size(),
                                 std::numeric_limits<float>::infinity());
  std::vector<ImagePoint> seen(patches_.size());
  DepthImage depths(camera_.width, camera_.height);
  for (std::size_t frame = 0; frame < views_.size(); ++frame) {
    if (!views_[frame]) {
      continue;
    }
    const CameraView &view = *views_[frame];
    executor_.forRange(patches_.size(), k_grain,
                       [&](std::size_t begin, std::size_t end) {
                         for (std::size_t i = begin; i < end; ++i) {
                           seen[i] = view.project(patches_[i]);
                         }
                       });
    depths.clear();
    for (const ImagePoint &patch : seen) {
      if (isInImage(patch)) {
        depths.add(patch, 0.5F * focal_length * patch_size / patch.depth +
                              k_edge_margin);
      }
    }
    executor_.forRange(
        patches_.size(), k_grain, [&](std::size_t begin, std::size_t end) {
          for (std::size_t i = begin; i < end; ++i) {
            // The first of equal frames stays.
            if (isInImage(seen[i])) {
              const float error = view.expectedError(seen[i].depth);
              if (error < least_error[i] && depths.isVisible(seen[i])) {
                least_error[i] = error;
                frame_of_patch_[i] = static_cast<std::uint32_t>(frame);
              }
            }
          }
        });
  }
}

void CloudColorizer::sortPointsByFrame() {
  // Counting sort; the points of a frame stay in the order of the cloud.
  const auto frame_of = [this](std::size_t point) {
    const std::uint32_t patch = patch_of_point_[point];
    return patch == kNone ? kNone : frame_of_patch_[patch];
  };
  first_point_.assign(views_.size() + 1, 0);
  for (std::size_t i = 0; i < cloud_.size(); ++i) {
    if (const std::uint32_t frame = frame_of(i); frame != kNone) {
      ++first_point_[frame + 1];
    }
  }
  for (std::size_t frame = 0; frame < views_.size(); ++frame) {
    first_point_[frame + 1] += first_point_[frame];
  }
  points_.resize(first_point_.back());
  std::vector<std::size_t> next = first_point_;
  for (std::size_t i = 0; i < cloud_.size(); ++i) {
    if (const std::uint32_t frame = frame_of(i); frame != kNone) {
      points_[next[frame]++] = static_cast<std::uint32_t>(i);
    }
  }
}

void CloudColorizer::addFrame(const msensor::CameraFrame &frame) {
  const std::size_t index = stats_.frames++;
  if (index >= views_.size()) {
    throw std::runtime_error("more camera frames than before: did the "
                             "recording change?");
  }
  const auto size = msensor::jpegSize(frame.jpeg);
  const bool readable = size.width != 0;
  if (readable &&
      (size.width != camera_.width || size.height != camera_.height)) {
    throw std::runtime_error("the camera calibration is for images of " +
                             sizeText(camera_.width, camera_.height) +
                             ", the recording has " +
                             sizeText(size.width, size.height));
  }
  const auto points = std::span(points_).subspan(
      first_point_[index], first_point_[index + 1] - first_point_[index]);
  if (points.empty()) {
    return;
  }
  const auto image = decodeJpeg(frame.jpeg);
  if (!image) {
    ++stats_.frames_unreadable;
    return;
  }
  ++stats_.frames_used;
  stats_.points_colored += points.size();
  // The nearest pixel. A point can be a little outside the image: the frame was
  // chosen for another point of its patch.
  const auto pixel = [](float position, unsigned int count) {
    return static_cast<unsigned int>(std::clamp(
        std::floor(position + 0.5F), 0.0F, static_cast<float>(count) - 1.0F));
  };
  for (const std::uint32_t point : points) {
    const ImagePoint seen = views_[index]->project(cloud_[point]);
    colors_[point] = image->at(pixel(seen.column, image->width),
                               pixel(seen.row, image->height));
  }
}

} // namespace mslam
