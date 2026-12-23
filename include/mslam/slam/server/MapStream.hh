#pragma once

#include "mslam/common/Points.hh"
#include "mslam/slam/server/StreamCursor.hh"
#include "slam.grpc.pb.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <grpcpp/grpcpp.h>
#include <memory>
#include <mutex>
#include <vector>

namespace mslam {

/// The map as the server's clients see it: every increment published since the
/// last clear(), in order. The SLAM registration map is bounded, so the
/// client-facing map is accumulated here (pointers only). An increment's index
/// is its offset in StreamMap; offsets restart at 0 in each epoch. Thread-safe;
/// no lock is held while concatenating, converting or writing.
class MapStream {
public:
  MapStream();

  /// O(1): the pointer is kept.
  void append(std::shared_ptr<const PointCloud> increment);
  /// Drops the history and starts a new epoch.
  void clear();
  /// Makes every waiting stream look at its stop flag again.
  void wake();

  /// The history concatenated. The pointers are copied in bounded slices; a
  /// clear() in between starts the copy over.
  PointCloud accumulated() const;

  /// The StreamMap RPC: returns when the client goes away or @p stopping is
  /// set.
  grpc::Status serve(grpc::ServerContext &context,
                     const sensors::MapStreamRequest &request,
                     grpc::ServerWriter<sensors::MapStreamChunk> &writer,
                     const std::atomic<bool> &stopping) const;

private:
  using Cursor = StreamCursor<std::shared_ptr<const PointCloud>>;

  enum class Wake { Stopped, NewEpoch, Data };

  Cursor open(const sensors::MapStreamRequest &request) const;
  /// Waits for work for @p cursor (or a poll period) and tops its queue up.
  Wake wait(Cursor &cursor, const std::atomic<bool> &stopping) const;
  std::vector<std::shared_ptr<const PointCloud>> copyHistory() const;

  mutable std::mutex mutex_;
  mutable std::condition_variable cv_;
  std::vector<std::shared_ptr<const PointCloud>> history_;
  std::uint64_t epoch_;
};

} // namespace mslam
