#include "mslam/slam/posegraph/PoseGraphBackend.hh"

#include "mslam/slam/Transform.hh"
#include "mslam/slam/posegraph/PoseGraphLog.hh"

#include <chrono>
#include <optional>

namespace mslam {

PoseGraphBackend::PoseGraphBackend(const PoseGraphParameters &parameters,
                                   std::shared_ptr<spdlog::logger> logger)
    : parameters_(parameters), logger_(logger), builder_(parameters),
      loop_closer_(parameters, logger),
      result_(std::make_shared<const PoseGraphResult>()) {
  if (!parameters_.synchronous) {
    worker_ = std::thread([this] { workerLoop(); });
  }
}

PoseGraphBackend::~PoseGraphBackend() {
  if (worker_.joinable()) {
    {
      const std::lock_guard lock(queue_mutex_);
      stop_ = true;
      queue_.clear(); // unprocessed keyframes are dropped
    }
    work_cv_.notify_all();
    worker_.join();
  }
}

PointCloud PoseGraphBackend::onScan(std::int64_t stamp_ns,
                                    const Eigen::Affine3d &T_odom_scan,
                                    const PointCloud &points_in_odom_frame,
                                    bool seed_scan) {
  PointCloud newly_owned;
  auto sealed = builder_.onScan(stamp_ns, T_odom_scan, points_in_odom_frame,
                                &newly_owned, seed_scan);
  if (sealed) {
    submit(std::move(*sealed));
  }
  return newly_owned;
}

void PoseGraphBackend::sealOpenKeyframe(CloseReason reason) {
  if (auto sealed = builder_.finish(reason)) {
    submit(std::move(*sealed));
  }
}

void PoseGraphBackend::finish() {
  sealOpenKeyframe();
  flush();
}

void PoseGraphBackend::submit(SealedKeyframe sealed) {
  ++sealed_count_;
  if (parameters_.synchronous) {
    process(std::move(sealed));
    return;
  }
  {
    const std::lock_guard lock(queue_mutex_);
    queue_.push_back(std::move(sealed));
  }
  work_cv_.notify_one();
}

void PoseGraphBackend::flush() {
  if (parameters_.synchronous) {
    return;
  }
  std::unique_lock lock(queue_mutex_);
  idle_cv_.wait(lock, [this] { return queue_.empty() && !busy_; });
}

void PoseGraphBackend::reset() {
  builder_.reset();
  sealed_count_ = 0;
  std::unique_lock lock(queue_mutex_, std::defer_lock);
  if (!parameters_.synchronous) {
    // The worker is idle once the queue is empty and busy_ is clear; it cannot
    // start new work while we hold the lock.
    lock.lock();
    queue_.clear();
    idle_cv_.wait(lock, [this] { return !busy_; });
  }
  graph_ = PoseGraph{};
  stats_ = PoseGraphStats{};
  rendered_.clear();
  rendered_poses_.clear();
  publish(false);
}

std::shared_ptr<const PoseGraphResult> PoseGraphBackend::latestResult() const {
  const std::lock_guard lock(result_mutex_);
  return result_;
}

void PoseGraphBackend::workerLoop() {
  std::unique_lock lock(queue_mutex_);
  while (true) {
    work_cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
    if (stop_) {
      return;
    }
    SealedKeyframe sealed = std::move(queue_.front());
    queue_.pop_front();
    busy_ = true;
    lock.unlock();
    process(std::move(sealed));
    lock.lock();
    busy_ = false;
    idle_cv_.notify_all();
  }
}

void PoseGraphBackend::process(SealedKeyframe sealed) {
  addKeyframe(sealed);
  if (logger_->should_log(spdlog::level::info)) {
    logKeyframe(*logger_, graph_, sealed, map_version_ > 0,
                stats_.owned_points);
  }
  const bool optimized = closeLoops();
  publish(optimized);
}

void PoseGraphBackend::addKeyframe(SealedKeyframe &sealed) {
  Keyframe keyframe;
  keyframe.id = graph_.keyframes.size();
  keyframe.stamp_ns = sealed.stamp_ns;
  keyframe.scan_count = sealed.scan_count;
  keyframe.pose_odom = sealed.pose_odom;
  keyframe.view = std::move(sealed.view);
  keyframe.mini_map = std::move(sealed.mini_map);

  if (keyframe.id == 0) {
    keyframe.pose = keyframe.pose_odom; // the gauge
    graph_.keyframes.push_back(std::move(keyframe));
  } else {
    const Keyframe &previous = graph_.keyframes.back();
    PoseEdge edge;
    edge.kind = EdgeKind::Odometry;
    edge.from = previous.id;
    edge.to = keyframe.id;
    edge.measured =
        Eigen::Affine3d(inverseRigid(previous.pose_odom) * keyframe.pose_odom);
    edge.information =
        informationFromSigmas(parameters_.odometry_sigma_translation,
                              parameters_.odometry_sigma_rotation);
    keyframe.pose = Eigen::Affine3d(previous.pose * edge.measured);
    graph_.keyframes.push_back(std::move(keyframe));
    graph_.edges.push_back(edge);
    ++stats_.odometry_edges;
  }

  const Keyframe &added = graph_.keyframes.back();
  stats_.keyframes = graph_.keyframes.size();
  if (added.view) {
    stats_.view_points += added.view->size();
  }
  if (added.mini_map) {
    stats_.owned_points += added.mini_map->size();
  }
}

bool PoseGraphBackend::closeLoops() {
  const std::size_t id = graph_.keyframes.size() - 1;
  if (id == 0) {
    return false;
  }
  const LoopCloseResult loops = loop_closer_.close(graph_, id);
  for (const auto &attempt : loops.attempts) {
    attempt.accepted ? ++stats_.candidates_accepted
                     : ++stats_.candidates_rejected;
  }
  if (loops.edges.empty()) {
    return false;
  }
  const std::size_t first_new_loop = graph_.edges.size();
  graph_.edges.insert(graph_.edges.end(), loops.edges.begin(),
                      loops.edges.end());
  stats_.loop_edges += loops.edges.size();
  optimize(first_new_loop);
  return true;
}

void PoseGraphBackend::optimize(std::size_t first_new_loop) {
  // Read before the optimizer moves anything (this only reads the graph).
  std::optional<OptimizationBaseline> before;
  if (logger_->should_log(spdlog::level::info)) {
    before = captureOptimizationBaseline(graph_, first_new_loop);
  }

  OptimizerOptions options;
  options.max_iterations = parameters_.optimizer_iterations;
  const auto start = std::chrono::steady_clock::now();
  stats_.last_optimization = optimizePoseGraph(graph_, options);
  stats_.optimizer_seconds +=
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
          .count();
  ++stats_.optimizations;
  if (before) {
    logOptimization(*logger_, graph_, stats_.last_optimization, *before);
  }
}

void PoseGraphBackend::publish(bool optimized) {
  auto result = std::make_shared<PoseGraphResult>();
  result->graph_version = ++version_;
  if (optimized) {
    ++map_version_;
  }
  result->map_version = map_version_;
  result->stats = stats_;
  result->edges = graph_.edges;

  const std::size_t count = graph_.keyframes.size();
  result->poses.reserve(count);
  result->poses_odom.reserve(count);
  result->map_clouds.reserve(count);
  result->mini_maps.reserve(count);
  result->views.reserve(count);
  rendered_.resize(count);
  rendered_poses_.resize(count);
  for (std::size_t k = 0; k < count; ++k) {
    const Keyframe &keyframe = graph_.keyframes[k];
    result->poses.push_back(keyframe.pose);
    result->poses_odom.push_back(keyframe.pose_odom);
    result->stamps_ns.push_back(keyframe.stamp_ns);
    result->mini_maps.push_back(keyframe.mini_map);
    result->views.push_back(keyframe.view);
    // Render again only the keyframes that moved (exact comparison: an
    // unmoved pose is bit-identical).
    if (!rendered_[k] ||
        !rendered_poses_[k].matrix().isApprox(keyframe.pose.matrix(), 0.0)) {
      PointCloud cloud = keyframe.mini_map ? *keyframe.mini_map : PointCloud{};
      transformCloud(keyframe.pose, cloud);
      rendered_[k] = std::make_shared<const PointCloud>(std::move(cloud));
      rendered_poses_[k] = keyframe.pose;
    }
    result->map_clouds.push_back(rendered_[k]);
  }
  if (count > 0 && map_version_ > 0) {
    result->T_map_odom = mapOdomCorrection(graph_.keyframes.back());
  }

  const std::lock_guard lock(result_mutex_);
  result_ = std::move(result);
}

} // namespace mslam
