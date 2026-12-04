// Browser API of the replay (WebSession.hh), called from a Web Worker
// (viewer/src/demo). Plain C functions, so the JavaScript side needs no embind.
// Times are seconds since the first record of the recording. A failing call
// returns -1 (or 0 for the non-counting ones) and mslam_error() holds the
// message. Output arrays are read through the module heap and stay valid until
// the next call that writes them; read them, then mslam_clear_outputs().

#include "WebSession.hh"

#include <array>
#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::unique_ptr<mslam::replay::WebSession> g_session;
std::string g_error;
/// Result rows of the last mslam_result_ptr() call: 8 doubles per scan.
std::vector<double> g_rows;

mslam::replay::WebSession &session() {
  if (!g_session) {
    throw std::runtime_error("mslam_init has not been called");
  }
  return *g_session;
}

template <typename T, typename Fn> T guarded(T failure, Fn &&fn) {
  try {
    return fn();
  } catch (const std::exception &error) {
    g_error = error.what();
    return failure;
  }
}

void buildRows() {
  const auto &session_ref = session();
  const auto &results = session_ref.replayer().results();
  g_rows.clear();
  g_rows.reserve(results.size() * 8);
  for (const auto &result : results) {
    g_rows.push_back(session_ref.secondsOf(result.timestamp_ns));
    for (const double value : result.pose) {
      g_rows.push_back(value);
    }
    g_rows.push_back(result.slam_ms);
  }
}

} // namespace

extern "C" {

/// Starts a session with the configuration file at `config_path` (in the module
/// file system).
int mslam_init(const char *config_path) {
  return guarded(-1, [&] {
    g_session.reset();
    g_session = std::make_unique<mslam::replay::WebSession>(config_path);
    g_error.clear();
    return 0;
  });
}

const char *mslam_error() { return g_error.c_str(); }

/// Queues one chunk (copied). Returns 0, or -1 for a corrupt chunk.
int mslam_push_chunk(const std::uint8_t *data, std::uint32_t size) {
  return guarded(-1, [&] {
    session().pushChunk(std::vector<std::uint8_t>(data, data + size));
    return 0;
  });
}

/// No more chunks: the last scans are flushed once the queue runs dry.
void mslam_end_input() {
  if (g_session) {
    g_session->endInput();
  }
}

/// Processes the records up to `until_s` seconds (a huge value means no limit),
/// stopping after `max_scans` scans (0 = no limit). Returns the scans
/// processed, or -1.
int mslam_advance(double until_s, std::uint32_t max_scans) {
  return guarded(-1, [&] {
    return static_cast<int>(session().advance(until_s, max_scans));
  });
}

int mslam_finished() { return g_session && g_session->finished() ? 1 : 0; }

std::uint32_t mslam_scans() {
  return g_session ? static_cast<std::uint32_t>(g_session->replayer().scans())
                   : 0U;
}

/// Map points (msensor Point3I: x y z intensity, 4 floats) gained since the
/// last mslam_clear_outputs().
std::uint32_t mslam_map_count() {
  return g_session ? static_cast<std::uint32_t>(
                         g_session->replayer().output().mapIncrements().size())
                   : 0U;
}
const void *mslam_map_ptr() {
  return g_session ? g_session->replayer().output().mapIncrements().data()
                   : nullptr;
}

/// The last processed scan in the map frame (4 floats per point).
std::uint32_t mslam_scan_count() {
  return g_session ? static_cast<std::uint32_t>(
                         g_session->replayer().output().scan().size())
                   : 0U;
}
const void *mslam_scan_ptr() {
  return g_session ? g_session->replayer().output().scan().data() : nullptr;
}

/// Scans processed since the last mslam_clear_outputs(): one row of 8 doubles
/// each (see buildRows).
std::uint32_t mslam_result_count() {
  return g_session ? static_cast<std::uint32_t>(
                         g_session->replayer().results().size())
                   : 0U;
}
const double *mslam_result_ptr() {
  if (!g_session) {
    return nullptr;
  }
  buildRows();
  return g_rows.data();
}

/// 1 when the map was cleared (pose graph: a loop correction) since the last
/// mslam_clear_outputs(): the caller drops its displayed map, then takes the
/// increments that follow.
int mslam_map_cleared() {
  return g_session && g_session->replayer().output().cleared() ? 1 : 0;
}

void mslam_clear_outputs() {
  if (g_session) {
    g_session->replayer().output().clearMapIncrements();
    g_session->replayer().output().clearFlags();
    g_session->replayer().clearResults();
  }
}

/// Published pose after the last advance (map frame once a loop closed): x y z
/// roll pitch yaw.
const double *mslam_pose_ptr() {
  static std::array<double, 6> pose{};
  if (g_session) {
    pose = g_session->replayer().publishedPose();
  }
  return pose.data();
}

void mslam_shutdown() { g_session.reset(); }

} // extern "C"
