#pragma once

// Which frames of a camera stream or recording mslam takes: MJPEG with bytes.

#include "camera.pb.h"
#include "msensor/interface/ICamera.hh"

#include <string>

namespace mslam {

inline bool isUsableFrame(const sensors::CameraStreamReply &reply) {
  return reply.encoding() == sensors::MJPEG && !reply.image_data().empty();
}

/// Stamp, sequence number and JPEG bytes unchanged.
inline msensor::CameraFrame
toCameraFrame(const sensors::CameraStreamReply &reply) {
  const std::string &image = reply.image_data();
  return {.header = {.timestamp = reply.header().timestamp(),
                     .sequence_number = reply.header().sequence_number()},
          .jpeg = {image.begin(), image.end()}};
}

} // namespace mslam
