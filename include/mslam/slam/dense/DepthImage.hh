#pragma once

#include "mslam/slam/dense/CameraView.hh"

#include <vector>

namespace mslam {

/// The distance to the nearest surface in each part of an image, to tell which
/// points something else hides from the camera. Coarser than the image: cells
/// of kCellSize pixels.
///
/// A surface seen at a flat angle from far away hides itself: its depth changes
/// by more than the tolerance within a cell. For a floor 1 m below the camera
/// that begins at about 3 m.
class DepthImage {
public:
  static constexpr float kCellSize = 8.0F;

  DepthImage(unsigned int width, unsigned int height);

  /// Forgets every surface.
  void clear();
  /// Adds a piece of surface that reaches @p radius pixels from @p centre,
  /// which must be in the image.
  void add(const ImagePoint &centre, float radius);
  /// Whether no surface added is clearly nearer to the camera than @p point,
  /// which must be in the image.
  bool isVisible(const ImagePoint &point) const;

private:
  int columns_;
  int rows_;
  std::vector<float> depths_;
};

} // namespace mslam
