#pragma once

// The live program's runs, as SlamServer knows them.

#include <string>

namespace mslam {

enum class RunState {
  Stopped, ///< no run since the program started
  Running,
  Saving, ///< stopped, and being written into its folder
  Saved,  ///< no run; the last one was saved
  Failed, ///< no run; the last one was not saved
};

/// The run that is going on, or else the last one.
struct RunStatus {
  RunState state = RunState::Stopped;
  std::string folder; ///< its name, without the path; empty: it has none
  bool raw_data = false;
  /// Running without a folder, and Failed: why it is not saved. Saved: what is
  /// missing in the folder, else empty.
  std::string message;
};

} // namespace mslam
