#include "mslam/slam/posegraph/KeyframeBuilder.hh"

#include "mslam/slam/posegraph/PoseGraph.hh"

#include <cmath>
#include <stdexcept>

namespace mslam {

namespace {

Point toPoint(const Eigen::Vector3d &position, float intensity) {
  Point point;
  point.x = static_cast<float>(position.x());
  point.y = static_cast<float>(position.y());
  point.z = static_cast<float>(position.z());
  point.intensity = intensity;
  return point;
}

/// Why the current keyframe closes when @p trigger opens the next one.
CloseReason closeReasonOf(StartTrigger trigger) {
  switch (trigger) {
  case StartTrigger::Angle:
    return CloseReason::Angle;
  case StartTrigger::Interval:
    return CloseReason::Interval;
  case StartTrigger::First: // no keyframe to close
  case StartTrigger::Distance:
    break;
  }
  return CloseReason::Distance;
}

} // namespace

KeyframeSelector::KeyframeSelector(double distance, double angle,
                                   double max_interval_s)
    : distance_(distance), angle_(angle),
      max_interval_ns_(static_cast<std::int64_t>(max_interval_s * 1e9)) {}

std::optional<StartTrigger>
KeyframeSelector::startTrigger(std::int64_t stamp_ns,
                               const Eigen::Affine3d &pose,
                               bool use_interval) const {
  if (!has_keyframe_) {
    return StartTrigger::First;
  }
  if ((pose.translation() - pose_.translation()).norm() > distance_) {
    return StartTrigger::Distance;
  }
  const Eigen::Matrix3d relative = pose_.linear().transpose() * pose.linear();
  if (Eigen::AngleAxisd(relative).angle() > angle_) {
    return StartTrigger::Angle;
  }
  if (use_interval && max_interval_ns_ > 0 &&
      stamp_ns - stamp_ns_ >= max_interval_ns_) {
    return StartTrigger::Interval;
  }
  return std::nullopt;
}

void KeyframeSelector::start(std::int64_t stamp_ns,
                             const Eigen::Affine3d &pose) {
  has_keyframe_ = true;
  stamp_ns_ = stamp_ns;
  pose_ = pose;
}

MiniMapBuilder::MiniMapBuilder(double voxel_size) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0) {
    throw std::invalid_argument("mini map voxel size must be positive");
  }
  inverse_voxel_size_ = 1.0 / voxel_size;
}

void MiniMapBuilder::begin(const Eigen::Affine3d &pose_odom) {
  odom_from_keyframe_ = pose_odom;
  slots_.clear();
  centroids_.clear();
  scan_count_ = 0;
}

void MiniMapBuilder::add(const PointCloud &points_in_odom) {
  const Eigen::Affine3d keyframe_from_odom = inverseRigid(odom_from_keyframe_);
  for (const auto &point : points_in_odom) {
    const Eigen::Vector3d p =
        keyframe_from_odom * Eigen::Vector3d(point.x, point.y, point.z);
    const auto [it, inserted] =
        slots_.try_emplace(voxelAt(p.x(), p.y(), p.z(), inverse_voxel_size_),
                           static_cast<std::uint32_t>(centroids_.size()));
    if (inserted) {
      centroids_.emplace_back();
    }
    centroids_[it->second].add(p.x(), p.y(), p.z(), point.intensity);
  }
  ++scan_count_;
}

PointCloud MiniMapBuilder::snapshot() const {
  PointCloud cloud;
  cloud.reserve(centroids_.size());
  for (const auto &centroid : centroids_) {
    cloud.push_back(toPoint(centroid.position(), centroid.meanIntensity()));
  }
  return cloud;
}

std::shared_ptr<const PointCloud> MiniMapBuilder::seal() {
  auto sealed = std::make_shared<const PointCloud>(snapshot());
  slots_.clear();
  centroids_.clear();
  scan_count_ = 0;
  return sealed;
}

OwnedMapBuilder::OwnedMapBuilder(double voxel_size,
                                 unsigned int max_points_per_voxel)
    : max_points_per_voxel_(max_points_per_voxel) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0) {
    throw std::invalid_argument("mini map voxel size must be positive");
  }
  if (max_points_per_voxel == 0) {
    throw std::invalid_argument("max points per voxel must be positive");
  }
  inverse_voxel_size_ = 1.0 / voxel_size;
}

void OwnedMapBuilder::begin(const Eigen::Affine3d &pose_odom) {
  odom_from_keyframe_ = pose_odom;
  open_slots_.clear();
  open_.clear();
  open_points_.clear();
}

Voxel3 OwnedMapBuilder::voxelOf(const Point &point) const {
  return voxelAt(point.x, point.y, point.z, inverse_voxel_size_);
}

PointCloud OwnedMapBuilder::add(const PointCloud &points_in_odom) {
  return max_points_per_voxel_ > 1 ? addPoints(points_in_odom)
                                   : addCentroids(points_in_odom);
}

PointCloud OwnedMapBuilder::addPoints(const PointCloud &points_in_odom) {
  const std::size_t first_new = open_points_.size();
  for (const auto &point : points_in_odom) {
    const Voxel3 voxel = voxelOf(point);
    if (sealed_.find(voxel) != sealed_.end()) {
      continue; // owned by an earlier keyframe, for good
    }
    const auto [it, inserted] = open_slots_.try_emplace(voxel, 0U);
    (void)inserted;
    if (it.value() >= max_points_per_voxel_) {
      continue; // this keyframe's voxel is full
    }
    ++it.value();
    open_points_.push_back(point);
  }
  return PointCloud(open_points_.begin() +
                        static_cast<std::ptrdiff_t>(first_new),
                    open_points_.end());
}

PointCloud OwnedMapBuilder::addCentroids(const PointCloud &points_in_odom) {
  const std::size_t first_new = open_.size();
  fresh_.clear();
  for (const auto &point : points_in_odom) {
    const Voxel3 voxel = voxelOf(point);
    if (sealed_.find(voxel) != sealed_.end()) {
      continue; // owned by an earlier keyframe, for good
    }
    const auto [it, inserted] = open_slots_.try_emplace(
        voxel, static_cast<std::uint32_t>(open_.size()));
    if (inserted) {
      open_.emplace_back();
      fresh_.emplace_back();
    }
    // The keyframe's centroid keeps every scan's points; the returned point
    // is only this scan's, and only for a voxel the scan made owned.
    open_[it->second].add(point.x, point.y, point.z, point.intensity);
    if (it->second >= first_new) {
      fresh_[it->second - first_new].add(point.x, point.y, point.z,
                                         point.intensity);
    }
  }

  PointCloud owned_now;
  owned_now.reserve(fresh_.size());
  for (const auto &centroid : fresh_) {
    owned_now.push_back(toPoint(centroid.position(), centroid.meanIntensity()));
  }
  return owned_now;
}

PointCloud OwnedMapBuilder::snapshot() const {
  const Eigen::Affine3d keyframe_from_odom = inverseRigid(odom_from_keyframe_);
  PointCloud cloud;
  if (max_points_per_voxel_ > 1) {
    cloud.reserve(open_points_.size());
    for (const auto &raw : open_points_) {
      const Eigen::Vector3d p =
          keyframe_from_odom * Eigen::Vector3d(raw.x, raw.y, raw.z);
      cloud.push_back(toPoint(p, raw.intensity));
    }
    return cloud;
  }
  cloud.reserve(open_.size());
  for (const auto &centroid : open_) {
    const Eigen::Vector3d p = keyframe_from_odom * centroid.position();
    cloud.push_back(toPoint(p, centroid.meanIntensity()));
  }
  return cloud;
}

std::shared_ptr<const PointCloud> OwnedMapBuilder::seal() {
  auto sealed = std::make_shared<const PointCloud>(snapshot());
  for (const auto &entry : open_slots_) {
    sealed_.insert(entry.first); // order irrelevant: a set
  }
  open_slots_.clear();
  open_.clear();
  open_points_.clear();
  return sealed;
}

void OwnedMapBuilder::reset() {
  sealed_.clear();
  open_slots_.clear();
  open_.clear();
  open_points_.clear();
  fresh_.clear();
}

KeyframeBuilder::KeyframeBuilder(const PoseGraphParameters &parameters)
    : selector_(parameters.keyframe_distance, parameters.keyframe_angle,
                parameters.keyframe_max_interval_s),
      mini_map_(parameters.mini_map_voxel_size),
      owned_(parameters.mini_map_voxel_size, parameters.max_points_per_voxel) {}

std::optional<SealedKeyframe>
KeyframeBuilder::onScan(std::int64_t stamp_ns,
                        const Eigen::Affine3d &T_odom_scan,
                        const PointCloud &points_in_odom_frame,
                        PointCloud *newly_owned, bool seed_scan) {
  std::optional<SealedKeyframe> sealed;
  if (const auto trigger =
          selector_.startTrigger(stamp_ns, T_odom_scan, !seed_scan)) {
    if (selector_.hasKeyframe()) {
      sealed = sealOpen(closeReasonOf(*trigger));
    }
    selector_.start(stamp_ns, T_odom_scan);
    open_pose_odom_ = T_odom_scan;
    open_stamp_ns_ = stamp_ns;
    mini_map_.begin(T_odom_scan);
    owned_.begin(T_odom_scan); // after the seal: its voxels are frozen now
  }
  mini_map_.add(points_in_odom_frame);
  PointCloud fresh = owned_.add(points_in_odom_frame);
  if (newly_owned != nullptr) {
    *newly_owned = std::move(fresh);
  }
  last_stamp_ns_ = stamp_ns;
  return sealed;
}

SealedKeyframe KeyframeBuilder::describeOpen(CloseReason reason) const {
  SealedKeyframe done;
  done.stamp_ns = open_stamp_ns_;
  done.last_stamp_ns = last_stamp_ns_;
  done.close_reason = reason;
  done.pose_odom = open_pose_odom_;
  done.scan_count = mini_map_.scanCount();
  return done;
}

SealedKeyframe KeyframeBuilder::openKeyframe() const {
  SealedKeyframe open = describeOpen(CloseReason::Finish);
  open.view = std::make_shared<const PointCloud>(mini_map_.snapshot());
  open.mini_map = std::make_shared<const PointCloud>(owned_.snapshot());
  return open;
}

SealedKeyframe KeyframeBuilder::sealOpen(CloseReason reason) {
  SealedKeyframe done = describeOpen(reason);
  done.view = mini_map_.seal();
  done.mini_map = owned_.seal();
  return done;
}

std::optional<SealedKeyframe> KeyframeBuilder::finish(CloseReason reason) {
  if (!selector_.hasKeyframe()) {
    return std::nullopt;
  }
  SealedKeyframe done = sealOpen(reason);
  selector_.reset();
  return done;
}

void KeyframeBuilder::reset() {
  selector_.reset();
  mini_map_.begin(Eigen::Affine3d::Identity());
  owned_.reset();
  open_pose_odom_ = Eigen::Affine3d::Identity();
  open_stamp_ns_ = 0;
  last_stamp_ns_ = 0;
}

} // namespace mslam
