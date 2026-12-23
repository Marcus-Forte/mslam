#pragma once

#include <limits>

namespace mslam {

/// How far the pose of the latest registered scan can be trusted, as the output
/// publishes it (PoseTrust of slam.proto).
struct PoseTrust {
  /// The largest sigma of the sensor position and rotation (ScanTrust);
  /// +infinity when the scan leaves a direction free or matched nothing.
  double position_sigma_m = std::numeric_limits<double>::infinity();
  double rotation_sigma_rad = std::numeric_limits<double>::infinity();
  /// The recent scans see too little structure (TrustMonitor).
  bool poorly_constrained = false;
};

} // namespace mslam
