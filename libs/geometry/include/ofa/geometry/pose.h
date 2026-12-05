#pragma once

#include <Eigen/Geometry>

namespace ofa::geometry {

// Rigid transform. T_A_B is the pose of frame B in frame A:
// p_A = T_A_B * p_B,  T_A_C = T_A_B * T_B_C,  T_B_A = T_A_B.inverse().
using Pose = Eigen::Isometry3d;

// Returns T_W_C for a camera at `eye` looking at `target`.
// +Z_C points to the target, +X_C is image right and perpendicular to `up`
// (no roll), +Y_C is image down.
// Requires eye != target and (target - eye) not parallel to `up`.
Pose lookAt(const Eigen::Vector3d& eye,
            const Eigen::Vector3d& target,
            const Eigen::Vector3d& up = Eigen::Vector3d::UnitZ());

}  // namespace ofa::geometry
