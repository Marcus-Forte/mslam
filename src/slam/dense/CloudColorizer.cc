#include "mslam/slam/dense/CloudColorizer.hh"

#include "mslam/slam/Transform.hh"

#include "msensor/conversions/camera_conversions.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace mslam {

namespace {

std::uint64_t distance(std::uint64_t a, std::uint64_t b) {
  return a < b ? b - a : a - b;
}

std::string sizeText(unsigned int width, unsigned int height) {
  return std::to_string(width) + "x" + std::to_string(height);
}

} // namespace

Eigen::Affine3d lidarFromCamera(const CameraCalibration &camera) {
  // The columns are the camera's x, y and z in the LiDAR frame when it looks
  // along the LiDAR's +x: x to the right is -y, y down is -z.
  Eigen::Matrix3d looking_forward;
  looking_forward << 0, 0, 1, //
      -1, 0, 0,               //
      0, -1, 0;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      eulerToRotation(Eigen::Vector3d(camera.rotation[0], camera.rotation[1],
                                      camera.rotation[2])) *
      looking_forward;
  pose.translation() = Eigen::Vector3d(
      camera.translation[0], camera.translation[1], camera.translation[2]);
  return pose;
}

CloudColorizer::CloudColorizer(const CameraCalibration &camera,
                               const Trajectory &trajectory, Sink sink)
    : camera_(camera), lidar_from_camera_(lidarFromCamera(camera)),
      trajectory_(trajectory), sink_(std::move(sink)) {
  if (trajectory.stamp() != TrajectoryStamp::ScanEnd) {
    throw std::invalid_argument(
        "the colours need a TUM trajectory: the CSV has the time of the first "
        "point of a scan, but its poses are those of the last one");
  }
}

void CloudColorizer::addFrame(msensor::CameraFrame frame) {
  ++stats_.frames;
  const auto size = msensor::jpegSize(frame.jpeg);
  const bool readable = size.width != 0; // if not, open() counts it
  if (readable &&
      (size.width != camera_.width || size.height != camera_.height)) {
    throw std::runtime_error("the camera calibration is for images of " +
                             sizeText(camera_.width, camera_.height) +
                             ", the recording has " +
                             sizeText(size.width, size.height));
  }
  Frame next;
  next.time_ns =
      frame.header.timestamp +
      static_cast<std::uint64_t>(std::llround(camera_.time_offset_ms * 1e6));
  next.jpeg = std::move(frame.jpeg);
  const auto place =
      std::ranges::upper_bound(frames_, next.time_ns, {}, &Frame::time_ns);
  frames_.insert(place, std::move(next));
  if (frames_.size() > kMaxFrames) { // on another clock, far ahead
    frames_.pop_front();
  }
  drain(false);
}

void CloudColorizer::addCloud(PointCloud cloud, std::uint64_t time_ns) {
  ++stats_.clouds;
  stats_.points += cloud.size();
  clouds_.push_back({time_ns, std::move(cloud)});
  drain(false);
}

void CloudColorizer::finish() { drain(true); }

void CloudColorizer::drain(bool flush) {
  while (!clouds_.empty()) {
    const std::uint64_t time_ns = clouds_.front().time_ns;
    const bool has_newer_frame =
        !frames_.empty() && frames_.back().time_ns >= time_ns;
    const bool waited = clouds_.back().time_ns > time_ns + kMaxWaitNs;
    if (!(flush || has_newer_frame || waited)) {
      return;
    }
    color(clouds_.front());
    clouds_.pop_front();
  }
}

const CloudColorizer::Frame *CloudColorizer::frameFor(std::uint64_t time_ns) {
  // Later clouds do not need a frame older than the last one before this one.
  while (frames_.size() > 1 && frames_[1].time_ns <= time_ns) {
    frames_.pop_front();
  }
  if (frames_.empty()) {
    return nullptr;
  }
  Frame *nearest = &frames_.front();
  if (frames_.size() > 1 && distance(frames_[1].time_ns, time_ns) <
                                distance(nearest->time_ns, time_ns)) {
    nearest = &frames_[1];
  }
  if (distance(nearest->time_ns, time_ns) > kMaxFrameDistanceNs) {
    return nullptr;
  }
  if (!nearest->opened) {
    open(*nearest);
  }
  return nearest->image ? nearest : nullptr;
}

void CloudColorizer::open(Frame &frame) {
  frame.opened = true;
  const auto pose = trajectory_.poseAt(frame.time_ns, kMaxPoseGapNs);
  if (!pose) {
    ++stats_.frames_without_pose;
    return;
  }
  frame.camera_from_map = (*pose * lidar_from_camera_).inverse();
  frame.image = decodeJpeg(frame.jpeg);
  ++(frame.image ? stats_.frames_used : stats_.frames_unreadable);
}

void CloudColorizer::color(const Cloud &cloud) {
  const Frame *frame = frameFor(cloud.time_ns);
  if (frame == nullptr) {
    ++stats_.clouds_without_frame;
    return;
  }
  colored_.clear();
  colors_.clear();
  for (const Point &point : cloud.points) {
    const Eigen::Vector3d seen =
        frame->camera_from_map * Eigen::Vector3d(point.x, point.y, point.z);
    if (!(seen.z() >= kMinDepth)) {
      continue;
    }
    // The nearest pixel; the centre of the first one is 0.
    const double column =
        std::floor(camera_.fx * seen.x() / seen.z() + camera_.cx + 0.5);
    const double row =
        std::floor(camera_.fy * seen.y() / seen.z() + camera_.cy + 0.5);
    if (!(column >= 0.0 && column < camera_.width && row >= 0.0 &&
          row < camera_.height)) {
      continue;
    }
    colored_.push_back(point);
    colors_.push_back(frame->image->at(static_cast<unsigned int>(column),
                                       static_cast<unsigned int>(row)));
  }
  stats_.points_colored += colored_.size();
  if (!colored_.empty()) {
    sink_(colored_, colors_);
  }
}

} // namespace mslam
