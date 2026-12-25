#pragma once

// The saves clients ask for (library slam_run): each into a new folder of
// `runs_folder`, named after the time of the request.

#include "mslam/slam/RunSaving.hh"
#include "mslam/slam/run/RunSaver.hh"

#include <memory>
#include <mutex>

namespace mslam {

class RequestedSaves final : public IRunSaving {
public:
  /// Saves into `config.runs_folder`, which is made if absent.
  /// \throws std::runtime_error if no folder can be made in it.
  RequestedSaves(const SlamConfiguration &config, ConfigSource source,
                 RunSource run_source, std::shared_ptr<spdlog::logger> logger);

  /// Refused outside open() .. close(), while a save is under way, or if the
  /// folder cannot be made.
  std::string requestSave() override;
  SaveStatus saveStatus() const override { return saver_.status(); }

  /// Takes requests from here on: the caller is about to poll the saver.
  void open();

  /// Takes no more requests. Once it returns none is being served, and a save
  /// accepted before goes on.
  void close();

  /// For the SLAM thread's poll(), and wait() at the end.
  RunSaver &saver() { return saver_; }

private:
  /// A new folder named after the local time, `_2`, `_3`, ... added while the
  /// name is taken: a clock can jump back.
  std::unique_ptr<RunWriter> makeFolder() const;

  const std::filesystem::path runs_folder_;
  std::mutex mutex_; ///< one request at a time
  bool open_ = false;
  RunSaver saver_;
};

} // namespace mslam
