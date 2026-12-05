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

// Pose of a camera frame C placed at `eye` and aimed at `target`, in the
// frame where eye / target / up are given (usually W), i.e. returns T_W_C.
//
// Camera convention (pinhole model, same as ObserverCamera):
//   +Z_C points from eye to target
//   +X_C is image right, perpendicular to `up` (no roll: the horizon is level)
//   +Y_C is image down
//
// Preconditions: eye != target, and (target - eye) is not parallel to up.
Pose lookAt(const Eigen::Vector3d& eye,
            const Eigen::Vector3d& target,
            const Eigen::Vector3d& up = Eigen::Vector3d::UnitZ());

}  // namespace ofa::geometry
