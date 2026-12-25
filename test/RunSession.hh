#pragma once

// A pipeline over a synthetic room, to have a run to save.

#include "PipelineReplay.hh"
#include "SyntheticScene.hh"

#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/run/RunWriter.hh"

#include <spdlog/spdlog.h>

#include <cstdint>
#include <memory>

namespace test {

inline std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

inline mslam::SlamConfiguration config(bool pose_graph) {
  mslam::SlamConfiguration out;
  out.with_imu = false;
  out.map_parameters.resolution = 0.1F;
  out.preprocessor.voxel_size = 0.1F;
  out.parameters.max_correspondence_distance = 0.3F;
  if (pose_graph) {
    out.strategy = mslam::SlamStrategy::PoseGraph;
    out.pose_graph.synchronous = false;
    out.pose_graph.keyframe_max_interval_s = 0.3;
  }
  return out;
}

struct Session {
  explicit Session(bool pose_graph = false,
                   std::shared_ptr<spdlog::logger> logger = silentLogger())
      : settings(config(pose_graph)),
        slam(logger, settings, mslam::replay::makeMappingMap(settings)),
        pipeline(slam, settings, logger, output) {}

  void feed(int count) {
    for (int i = 0; i < count; ++i, ++scans) {
      mslam::Scan scan;
      scan.header.timestamp = 1'000'000'000ULL + scans * 100'000'000ULL;
      scan.points = test::sampleRoom(100.0F, 1);
      pipeline.processScan(scan, {});
    }
  }

  mslam::SlamConfiguration settings;
  mslam::Slam slam;
  mslam::replay::SilentOutput output;
  mslam::SlamPipeline pipeline;
  std::uint64_t scans = 0;
};

inline const mslam::ConfigSource k_source = {
    .path = "a.jsonc", .text = "{}\n", .overrides = {}};
inline const mslam::RunSource k_recording = {
    .live = false, .name = "rec.pbscan", .hash = "00000000000000ab"};

} // namespace test
