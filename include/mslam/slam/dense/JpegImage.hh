#pragma once

#include "mslam/common/Points.hh"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/// A decoded image, row by row from the top left.
struct RgbImage {
  unsigned int width = 0;
  unsigned int height = 0;
  std::vector<Rgb> pixels;

  const Rgb &at(unsigned int column, unsigned int row) const {
    return pixels[static_cast<std::size_t>(row) * width + column];
  }
};

/// Decodes a JPEG (library slam_dense, libjpeg); nullopt if the bytes are not
/// a complete one.
std::optional<RgbImage> decodeJpeg(std::span<const std::uint8_t> jpeg);

} // namespace mslam
