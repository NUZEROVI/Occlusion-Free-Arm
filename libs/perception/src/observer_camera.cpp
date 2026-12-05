#include "ofa/perception/observer_camera.h"

#include <cmath>
#include <cstddef>

namespace ofa::perception {

namespace {

// Image rectangle at depth d, in C. +Y_C is image down, so the top edge has
// y = -halfHeight.
std::array<Eigen::Vector3d, 4> planeCornersCamera(const ObserverCamera& cam, double d) {
  const double halfHeight = d * std::tan(0.5 * cam.verticalFovRad);
  const double halfWidth = halfHeight * cam.aspect;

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
    corners_W[i] = cam.T_W_C * nearCorners_C[i];
    corners_W[i + 4] = cam.T_W_C * farCorners_C[i];
  }
  return corners_W;
}

bool isInFrustum(const ObserverCamera& cam, const Eigen::Vector3d& p_W) {
  const Eigen::Vector3d p_C = cam.T_W_C.inverse() * p_W;
  const double depth = p_C.z();
  if (depth < cam.nearDist || depth > cam.farDist) {
    return false;
  }
  const double halfHeight = depth * std::tan(0.5 * cam.verticalFovRad);
  return std::abs(p_C.y()) <= halfHeight && std::abs(p_C.x()) <= halfHeight * cam.aspect;
}

}  // namespace ofa::perception
