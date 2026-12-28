#include "mslam/slam/server/KeyframeStream.hh"

#include "mslam/slam/Conversion.hh"
#include "mslam/slam/server/LatestValue.hh"
#include "mslam/slam/server/StatusConversion.hh"

#include <algorithm>
#include <grpcpp/support/sync_stream.h>

namespace mslam {

KeyframeStream::KeyframeStream() : epoch_(initialEpoch()) {}

std::optional<std::size_t>
KeyframeStream::add(std::uint64_t id, const Eigen::Affine3d &pose,
                    std::shared_ptr<const PointCloud> cloud) {
  StoredKeyframe stored{std::move(cloud), toPoseQuat(pose)};
  {
    std::scoped_lock lock(mutex_);
    if (id != keyframes_.size()) {
      return keyframes_.size();
    }
    keyframes_.push_back(std::move(stored));
  }
  cv_.notify_all();
  return std::nullopt;
}

void KeyframeStream::setPoses(std::uint64_t graph_version,
                              std::span<const Eigen::Affine3d> poses) {
  auto table = std::make_shared<PoseTable>();
  table->graph_version = graph_version;
  table->poses.reserve(poses.size());
  for (const auto &pose : poses) {
    table->poses.push_back(toPoseQuat(pose));
  }
  {
    std::scoped_lock lock(mutex_);
    pose_table_ = std::move(table);
  }
  cv_.notify_all();
}

void KeyframeStream::clear() {
  {
    std::scoped_lock lock(mutex_);
    keyframes_.clear();
    pose_table_.reset();
    epoch_ = nextEpoch(epoch_);
  }
  cv_.notify_all();
}

void KeyframeStream::wake() {
  // As LatestValue::wake().
  {
    std::scoped_lock lock(mutex_);
  }
  cv_.notify_all();
}

KeyframeStream::Client
KeyframeStream::open(const sensors::KeyframeStreamRequest &request) const {
  std::scoped_lock lock(mutex_);
  return Client{
      {epoch_, keyframes_.size(), request.epoch(), request.next_keyframe_id()},
      nullptr};
}

bool KeyframeStream::tableDue(const Client &client) const {
  if (!pose_table_) {
    return false;
  }
  // Due when the table changed, or when keyframes went out that the
  // (unchanged) table covers but did not reach yet.
  const std::uint64_t covered_now = std::min<std::uint64_t>(
      pose_table_->poses.size(), client.cursor.offset());
  return pose_table_ != client.sent_table || covered_now > client.table_covered;
}

KeyframeStream::Wake
KeyframeStream::wait(Client &client, std::shared_ptr<const PoseTable> &table,
                     const std::atomic<bool> &stopping) const {
  std::unique_lock lock(mutex_);
  cv_.wait_for(lock, kStreamPollPeriod, [&]() {
    return stopping.load() || client.cursor.hasWork(epoch_, keyframes_) ||
           tableDue(client);
  });
  if (stopping.load()) {
    return Wake::Stopped;
  }
  if (client.cursor.follow(epoch_)) {
    client.sent_table.reset();
    client.table_covered = 0;
    return Wake::NewEpoch;
  }
  client.cursor.topUp(keyframes_);
  if (client.cursor.pending().empty() && tableDue(client)) {
    table = pose_table_;
  }
  return Wake::Data;
}

sensors::KeyframeStreamMessage
KeyframeStream::addedMessage(const Client &client) {
  const StoredKeyframe &front = client.cursor.pending().front();
  sensors::KeyframeStreamMessage message;
  auto *added = message.mutable_added();
  added->set_epoch(client.cursor.epoch());
  added->set_id(client.cursor.offset());
  *added->mutable_pose() = front.pose;
  if (front.cloud) {
    *added->mutable_cloud() = toGRPC(*front.cloud);
  }
  return message;
}

sensors::KeyframeStreamMessage
KeyframeStream::posesMessage(Client &client,
                             std::shared_ptr<const PoseTable> table) {
  const std::uint64_t covered =
      std::min<std::uint64_t>(table->poses.size(), client.cursor.offset());
  sensors::KeyframeStreamMessage message;
  auto *poses = message.mutable_poses();
  poses->set_epoch(client.cursor.epoch());
  poses->set_graph_version(table->graph_version);
  for (std::uint64_t id = 0; id < covered; ++id) {
    auto *entry = poses->add_poses();
    entry->set_id(id);
    *entry->mutable_pose() = table->poses[id];
  }
  client.sent_table = std::move(table);
  client.table_covered = covered;
  return message;
}

grpc::Status KeyframeStream::serve(
    grpc::ServerContext &context, const sensors::KeyframeStreamRequest &request,
    grpc::ServerWriter<sensors::KeyframeStreamMessage> &writer,
    const std::atomic<bool> &stopping) const {
  Client client = open(request);
  const auto announce = [&]() {
    sensors::KeyframeStreamMessage message;
    message.mutable_epoch_reset()->set_epoch(client.cursor.epoch());
    return writer.Write(message);
  };
  if (!announce()) {
    return grpc::Status::OK;
  }

  while (!context.IsCancelled() && !stopping.load()) {
    std::shared_ptr<const PoseTable> table;
    const Wake wake = wait(client, table, stopping);
    if (wake == Wake::Stopped) {
      break;
    }
    bool sent = true;
    if (wake == Wake::NewEpoch) {
      sent = announce();
    } else if (!client.cursor.pending().empty()) {
      // One keyframe per message: a cloud can be large.
      const auto message = addedMessage(client);
      client.cursor.consume(1);
      sent = writer.Write(message);
    } else if (table) {
      sent = writer.Write(posesMessage(client, std::move(table)));
    }
    if (!sent) {
      break;
    }
  }

  return grpc::Status::OK;
}

} // namespace mslam
