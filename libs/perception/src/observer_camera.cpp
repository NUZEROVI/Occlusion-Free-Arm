#include "ofa/perception/observer_camera.h"

#include <cmath>
#include <cstddef>

namespace ofa::perception {

namespace {

// Corners of the image rectangle at distance d along +Z_C, in camera frame C.
// Order: top-left, top-right, bottom-right, bottom-left.
// +Y_C points DOWN in the image, so the top edge has y = -halfHeight.
std::array<Eigen::Vector3d, 4> planeCornersCamera(const ObserverCamera& cam, double d) {
  // Right triangle seen from the side: adjacent = d, angle = fov / 2.
  const double halfHeight = d * std::tan(0.5 * cam.verticalFovRad);
  const double halfWidth = halfHeight * cam.aspect;  // aspect = width / height

  return {{
      {-halfWidth, -halfHeight, d},  // top-left
      {halfWidth, -halfHeight, d},   // top-right
      {halfWidth, halfHeight, d},    // bottom-right
      {-halfWidth, halfHeight, d},   // bottom-left
  }};
}

}  // namespace

std::array<Eigen::Vector3d, 8> frustumCornersWorld(const ObserverCamera& cam) {
  const auto nearCorners_C = planeCornersCamera(cam, cam.nearDist);
  const auto farCorners_C = planeCornersCamera(cam, cam.farDist);

  std::array<Eigen::Vector3d, 8> corners_W;
  for (std::size_t i = 0; i < 4; ++i) {
    // Isometry3d * Vector3d transforms a POINT: rotation and translation.
    corners_W[i] = cam.T_W_C * nearCorners_C[i];     // p_W = T_W_C * p_C
    corners_W[i + 4] = cam.T_W_C * farCorners_C[i];
  }
  return corners_W;
}

}  // namespace ofa::perception
