#pragma once

// Saving a run that a client asks for, as SlamServer knows it.

#include <string>

namespace mslam {

enum class SaveState {
  None,   ///< no save asked for yet
  Saving, ///< asked for: waiting for the SLAM thread's copy, or being written
  Saved,
  Failed,
};

/// The last save asked for.
struct SaveStatus {
  SaveState state = SaveState::None;
  std::string folder; ///< its name, without the path
  std::string error;  ///< Failed: why
};

class IRunSaving {
public:
  virtual ~IRunSaving() = default;

  /// Any thread. Wants the run saved into a new folder and returns its name at
  /// once.
  /// \throws std::runtime_error with the reason if refused.
  virtual std::string requestSave() = 0;

  /// Any thread; never waits.
  virtual SaveStatus saveStatus() const = 0;
};

} // namespace mslam
