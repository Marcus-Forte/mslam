#pragma once

#include "mslam/slam/CameraStatus.hh"
#include "mslam/slam/ConfidenceStatus.hh"
#include "mslam/slam/LocalizationStatus.hh"
#include "mslam/slam/SensorStatus.hh"
#include "mslam/slam/SlamOutput.hh"
#include "slam.pb.h"

#include <Eigen/Geometry>
#include <optional>

/// The SLAM types as the messages of slam.proto. Plain functions: they read
/// their argument only, so callers run them outside their locks.
namespace mslam {

sensors::LocalizationState toGRPC(LocalizationState state);
sensors::AlignmentReason toGRPC(AlignmentReason reason);
sensors::RequestKind toGRPC(RequestKind kind);
sensors::RequestResult toGRPC(RequestResult result);
sensors::SensorLink toGRPC(SensorLink link);
sensors::CameraFeed toGRPC(CameraFeed feed);
sensors::SlamMode toGRPC(SlamMode mode);
sensors::SlamStrategy toGRPC(SlamStrategy strategy);

/// nullopt for a mode this server does not know (a newer client).
std::optional<SlamMode> fromGRPC(sensors::SlamMode mode);

/// The localization state a client is told: UNKNOWN outside localization.
sensors::LocalizationState wireState(const LocalizationStatus &status);

/// @p pose with its rotation as a unit quaternion.
sensors::PoseQuat toPoseQuat(const Eigen::Affine3d &pose);

/// A request that has not ended yet (id 0) is "none", whatever its default
/// result field says.
void fill(sensors::RequestOutcome *out, const RequestOutcome &outcome);
void fill(sensors::ScanConfidence *out, const ScanConfidenceStatus &status);
/// The window's millimetres and milliradians go out in metres and radians.
void fill(sensors::ConfidenceWindow *out, const ConfidenceWindow &window);
void fill(sensors::LocalizationStatus *out, const LocalizationStatus &status);
/// The sensor link fields of the status.
void fill(sensors::SlamStatus *out, const SensorStatus &status);
void fill(sensors::CameraStatus *out, const CameraStatus &status);
/// The pose-graph fields of the status (strategy and counters).
void fill(sensors::SlamStatus *out, const GraphStatus &status);

} // namespace mslam
