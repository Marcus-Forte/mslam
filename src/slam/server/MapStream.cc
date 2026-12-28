#include "mslam/slam/server/MapStream.hh"

#include "mslam/slam/Conversion.hh"
#include "mslam/slam/server/LatestValue.hh"

#include <algorithm>
#include <cstddef>
#include <grpcpp/support/sync_stream.h>
#include <span>

namespace mslam {

namespace {

// StreamMap limits. The cap keeps a chunk (16 bytes per point) well under
// gRPC's default 4 MiB client limit.
constexpr std::uint32_t g_default_points_per_chunk = 65536;
constexpr std::uint32_t g_max_points_per_chunk = 200000;

std::size_t pointsPerChunk(std::uint32_t requested) {
  if (requested == 0) {
    return g_default_points_per_chunk;
  }
  return std::min(requested, g_max_points_per_chunk);
}

/// Concatenates whole increments up to @p max_points (an oversized one goes
/// alone); empty ones are absorbed. Sets @p consumed to the increments taken.
PointCloud
takeChunk(std::span<const std::shared_ptr<const PointCloud>> increments,
          std::size_t max_points, std::size_t &consumed) {
  PointCloud points;
  consumed = 0;
  while (consumed < increments.size()) {
    const auto &increment = *increments[consumed];
    if (!points.empty() && points.size() + increment.size() > max_points) {
      break;
    }
    points.insert(points.end(), increment.begin(), increment.end());
    ++consumed;
  }
  return points;
}

sensors::MapStreamChunk chunkHeader(std::uint64_t epoch,
                                    std::uint64_t first_offset,
                                    std::uint64_t next_offset) {
  sensors::MapStreamChunk chunk;
  chunk.set_epoch(epoch);
  chunk.set_first_offset(first_offset);
  chunk.set_next_offset(next_offset);
  return chunk;
}

} // namespace

MapStream::MapStream() : epoch_(initialEpoch()) {}

void MapStream::append(std::shared_ptr<const PointCloud> increment) {
  std::scoped_lock lock(mutex_);
  history_.emplace_back(std::move(increment));
  cv_.notify_all();
}

void MapStream::clear() {
  {
    std::scoped_lock lock(mutex_);
    history_.clear();
    // Open streams see the new epoch the next time they wake.
    epoch_ = nextEpoch(epoch_);
  }
  cv_.notify_all();
}

void MapStream::wake() {
  // As LatestValue::wake().
  {
    std::scoped_lock lock(mutex_);
  }
  cv_.notify_all();
}

std::vector<std::shared_ptr<const PointCloud>> MapStream::copyHistory() const {
  // Copy the pointer list in bounded slices so the SLAM thread never waits
  // long on the mutex; start over if a clear() intervenes.
  std::vector<std::shared_ptr<const PointCloud>> history;
  Cursor cursor(0, 0, 0, 0); // no epoch is 0: the first follow() sets it
  for (bool complete = false; !complete;) {
    bool restarted = false;
    {
      std::scoped_lock lock(mutex_);
      restarted = cursor.follow(epoch_);
      cursor.topUp(history_);
      complete = cursor.offset() + cursor.pending().size() == history_.size();
    }
    if (restarted) {
      history.clear();
    }
    history.insert(history.end(), cursor.pending().begin(),
                   cursor.pending().end());
    cursor.consume(cursor.pending().size());
  }
  return history;
}

PointCloud MapStream::accumulated() const {
  const auto history = copyHistory();
  std::size_t total_points = 0;
  for (const auto &chunk : history) {
    total_points += chunk->size();
  }

  PointCloud full_map;
  full_map.reserve(total_points);
  for (const auto &chunk : history) {
    full_map.insert(full_map.end(), chunk->begin(), chunk->end());
  }
  return full_map;
}

MapStream::Cursor
MapStream::open(const sensors::MapStreamRequest &request) const {
  std::scoped_lock lock(mutex_);
  return Cursor(epoch_, history_.size(), request.epoch(),
                request.start_offset());
}

MapStream::Wake MapStream::wait(Cursor &cursor,
                                const std::atomic<bool> &stopping) const {
  std::unique_lock lock(mutex_);
  cv_.wait_for(lock, kStreamPollPeriod, [&]() {
    return stopping.load() || cursor.hasWork(epoch_, history_);
  });
  if (stopping.load()) {
    return Wake::Stopped;
  }
  if (cursor.follow(epoch_)) {
    return Wake::NewEpoch;
  }
  cursor.topUp(history_);
  return Wake::Data;
}

grpc::Status
MapStream::serve(grpc::ServerContext &context,
                 const sensors::MapStreamRequest &request,
                 grpc::ServerWriter<sensors::MapStreamChunk> &writer,
                 const std::atomic<bool> &stopping) const {
  const std::size_t max_points = pointsPerChunk(request.max_points_per_chunk());
  Cursor cursor = open(request);
  // An empty chunk tells the client the epoch and offset, before any data.
  const auto announce = [&]() {
    return writer.Write(
        chunkHeader(cursor.epoch(), cursor.offset(), cursor.offset()));
  };
  if (!announce()) {
    return grpc::Status::OK;
  }

  while (!context.IsCancelled() && !stopping.load()) {
    const Wake wake = wait(cursor, stopping);
    if (wake == Wake::Stopped) {
      break;
    }
    if (wake == Wake::NewEpoch) {
      if (!announce()) {
        break;
      }
      continue;
    }

    const std::uint64_t first_offset = cursor.offset();
    std::size_t consumed = 0;
    const PointCloud points = takeChunk(cursor.pending(), max_points, consumed);
    cursor.consume(consumed);
    if (points.empty()) {
      continue; // nothing queued, or only empty increments
    }

    auto chunk = chunkHeader(cursor.epoch(), first_offset, cursor.offset());
    *chunk.mutable_points() = toGRPC(points);
    if (!writer.Write(chunk)) {
      break;
    }
  }

  return grpc::Status::OK;
}

} // namespace mslam
