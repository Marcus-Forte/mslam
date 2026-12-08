#pragma once

#include "mslam/config/IConfig.hh"
#include <filesystem>

namespace mslam {

/// Checks `preprocessor.deskew_translation` against the keys it needs: when it
/// is on, `preprocessor.deskew` must be on, `preprocessor.points_per_second`
/// must not be 0 and `imu` must be on (the translation is removed with the
/// IMU's velocity and bias, at the times the point rate gives).
/// \throws std::runtime_error naming the keys.
void validateDeskewTranslation(const SlamConfiguration &config);

class JsonConfig : public IConfig {
public:
  JsonConfig(const std::filesystem::path &config_file);
  void load() override;

private:
  std::filesystem::path config_file_;
};

} // namespace mslam