#pragma once

#include <Eigen/Geometry>

namespace ofa::geometry {

// Rigid-body transform (rotation + translation), stored as a 4x4 matrix.
//
// Naming convention used throughout the project:
//   T_A_B  = pose of frame B expressed in frame A
//   p_A    = T_A_B * p_B
//   T_A_C  = T_A_B * T_B_C      (the inner B cancels)
//   T_B_A  = T_A_B.inverse()
using Pose = Eigen::Isometry3d;

}  // namespace ofa::geometry
