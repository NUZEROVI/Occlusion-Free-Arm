#pragma once

#include <Eigen/Geometry>

namespace ofa::geometry {

// Rigid transform. T_A_B is the pose of frame B in frame A (the textbook's
// ^A_B T): its columns are B's axes and origin written in A, so it also maps
// coordinates in B to coordinates in A:
//   p_A = T_A_B * p_B,  T_A_C = T_A_B * T_B_C,  T_B_A = T_A_B.inverse().
// Names in code that is tied to a frame:
//   p_A            a point or direction written in A; a direction uses only the rotation
//   R_A_B          the rotation of T_A_B; its columns xB_A, yB_A, zB_A are B's axes in A
//   T_A_B_atGrasp  a pose of the same two frames at a particular moment
// A motion within one frame moves points without changing their frame, so it
// is named for what it does instead. Frame-agnostic geometry works in the
// frame of its input and leaves names bare.
using Pose = Eigen::Isometry3d;

// Returns T_W_C for a camera at `eye_W` looking at `target_W`.
// +Z_C points to the target, +X_C is image right and perpendicular to `up_W`
// (no roll), +Y_C is image down.
// Requires eye_W != target_W and (target_W - eye_W) not parallel to `up_W`.
Pose lookAt(const Eigen::Vector3d& eye_W,
            const Eigen::Vector3d& target_W,
            const Eigen::Vector3d& up_W = Eigen::Vector3d::UnitZ());

}  // namespace ofa::geometry
