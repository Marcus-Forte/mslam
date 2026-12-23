#pragma once

#include "mslam/common/Points.hh"
#include "mslam/slam/server/StreamCursor.hh"
#include "slam.grpc.pb.h"

#include <Eigen/Geometry>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <grpcpp/grpcpp.h>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/// The keyframes of the pose-graph strategy and their latest pose table. It has
/// its own epoch, not the map's: the map epoch also changes whenever an
/// optimization makes the pipeline re-send the point map, while the keyframes
/// and their clouds stay valid then. Thread-safe; no lock is held while
/// converting or writing.
class KeyframeStream {
public:
  KeyframeStream();

  /// Keeps keyframe @p id, whose @p cloud is in the keyframe frame. Ids are
  /// consecutive from 0 in each epoch; any other is not stored, and the number
  /// of keyframes held is returned. O(1).
  std::optional<std::size_t> add(std::uint64_t id, const Eigen::Affine3d &pose,
                                 std::shared_ptr<const PointCloud> cloud);
  /// Replaces the pose table: the map-frame poses of keyframes
  /// [0, poses.size()). Converted outside the lock.
  void setPoses(std::uint64_t graph_version,
                std::span<const Eigen::Affine3d> poses);
  /// Drops the keyframes and the pose table and starts a new epoch.
  void clear();
  /// Makes every waiting stream look at its stop flag again.
  void wake();

  /// The StreamKeyframes RPC: returns when the client goes away or @p stopping
  /// is set.
  grpc::Status serve(grpc::ServerContext &context,
                     const sensors::KeyframeStreamRequest &request,
                     grpc::ServerWriter<sensors::KeyframeStreamMessage> &writer,
                     const std::atomic<bool> &stopping) const;

private:
  struct StoredKeyframe {
    std::shared_ptr<const PointCloud> cloud; // keyframe frame
    sensors::PoseQuat pose;                  // map frame, when it was added
  };
  struct PoseTable {
    std::uint64_t graph_version = 0;
    std::vector<sensors::PoseQuat> poses; // index = keyframe id
  };

  /// What one stream has sent.
  struct Client {
    StreamCursor<StoredKeyframe> cursor;
    std::shared_ptr<const PoseTable> sent_table;
    std::uint64_t table_covered = 0; ///< poses of sent_table that went out
  };

  enum class Wake { Stopped, NewEpoch, Data };

  Client open(const sensors::KeyframeStreamRequest &request) const;
  /// Waits for work for @p client (or a poll period) and tops its queue up.
  /// With nothing queued, @p table is the pose table to send, if one is due.
  Wake wait(Client &client, std::shared_ptr<const PoseTable> &table,
            const std::atomic<bool> &stopping) const;
  /// Under mutex_.
  bool tableDue(const Client &client) const;

  /// The first queued keyframe.
  static sensors::KeyframeStreamMessage addedMessage(const Client &client);
  /// The poses of the keyframes @p client has; records them as sent.
  static sensors::KeyframeStreamMessage
  posesMessage(Client &client, std::shared_ptr<const PoseTable> table);

  mutable std::mutex mutex_;
  mutable std::condition_variable cv_;
  std::uint64_t epoch_;
  std::vector<StoredKeyframe> keyframes_; // index = keyframe id
  std::shared_ptr<const PoseTable> pose_table_;
};

} // namespace mslam
