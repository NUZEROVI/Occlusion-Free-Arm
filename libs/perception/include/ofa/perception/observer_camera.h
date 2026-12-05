#pragma once

#include <array>

#include <Eigen/Core>

#include "ofa/geometry/pose.h"

namespace ofa::perception {

// Fixed camera from which target visibility is measured.
// Frame C: +Z_C viewing direction, +X_C image right, +Y_C image down.
struct ObserverCamera {
  geometry::Pose T_W_C = geometry::Pose::Identity();
  double verticalFovRad = 0.8;  // full vertical field of view
  double aspect = 4.0 / 3.0;    // width / height
  double nearDist = 0.1;        // metres, > 0
  double farDist = 2.0;         // metres, > nearDist
};

// Frustum corners in W: [0..3] near plane, [4..7] far plane, each ordered
// top-left, top-right, bottom-right, bottom-left as seen in the image.
std::array<Eigen::Vector3d, 8> frustumCornersWorld(const ObserverCamera& cam);

// True if p_W lies inside the frustum, its boundary included.
bool isInFrustum(const ObserverCamera& cam, const Eigen::Vector3d& p_W);

}  // namespace ofa::perception
