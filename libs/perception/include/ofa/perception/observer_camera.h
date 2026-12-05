#pragma once

#include <array>

#include <Eigen/Core>

#include "ofa/geometry/pose.h"

namespace ofa::perception {

// The fixed observer camera placed in the scene.
// This is NOT the VTK view camera; visibility is measured from this camera.
//
// Camera frame C (same convention as the pinhole model in computer vision):
//   +Z_C : viewing direction
//   +X_C : image right
//   +Y_C : image down
struct ObserverCamera {
  geometry::Pose T_W_C = geometry::Pose::Identity();  // pose of C in W
  double verticalFovRad = 0.8;  // full vertical field of view, radians
  double aspect = 4.0 / 3.0;    // image width / image height
  double nearDist = 0.1;        // metres along +Z_C, > 0
  double farDist = 2.0;         // metres along +Z_C, > nearDist
};

// Returns the 8 corners of the viewing frustum, expressed in world frame W.
//
// Index layout:
//   [0..3] near plane, [4..7] far plane
//   on each plane, as seen in the image:
//     top-left, top-right, bottom-right, bottom-left
std::array<Eigen::Vector3d, 8> frustumCornersWorld(const ObserverCamera& cam);

}  // namespace ofa::perception
