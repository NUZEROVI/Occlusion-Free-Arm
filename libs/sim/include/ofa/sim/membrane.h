#pragma once

#include <vector>

#include <Eigen/Core>

#include "ofa/geometry/pose.h"
#include "ofa/geometry/triangle_mesh.h"

namespace ofa::sim {

// A sheet that a gripper can grasp and pull. The pull is geometric, not
// physical, and edge lengths are not kept. While grasped, each vertex blends
// between staying where it was at the grasp and moving rigidly with the
// gripper, with weight
//   w = dPinned / (dPinned + dGrasped)
// measured on the flat rest sheet: 1 for grasped vertices, 0 for pinned ones.
// With no pinned vertices the whole sheet moves rigidly with the gripper.
class Membrane {
 public:
  // `rest` is the sheet laid flat, in W; the membrane starts in that shape.
  // Pinned vertices never move.
  Membrane(geometry::TriangleMesh rest, const std::vector<int>& pinned);

  // Current shape, in W, with the triangles of the rest sheet.
  const geometry::TriangleMesh& mesh() const { return mesh_; }
  bool isGrasped() const { return grasped_; }

  // Distance from `p_W` to the nearest unpinned vertex of the current shape,
  // or infinity if every vertex is pinned. grasp() at a TCP binds something
  // exactly when this distance at the TCP is at most the radius.
  double distanceToNearestFree(const Eigen::Vector3d& p_W) const;

  // Binds the unpinned vertices that are now within `radius` of the TCP (the
  // origin of G) and returns how many. With none in reach nothing changes and
  // the membrane stays released. Requires the membrane to be released.
  int grasp(const geometry::Pose& T_W_G, double radius);

  // Moves the vertices for the gripper's current pose. Does nothing unless
  // grasped.
  void follow(const geometry::Pose& T_W_G);

  // Leaves the membrane in its current shape, no longer following the gripper.
  void release();

 private:
  geometry::TriangleMesh rest_;
  geometry::TriangleMesh mesh_;
  std::vector<int> pinned_;
  std::vector<char> isPinned_;

  // Set by grasp().
  bool grasped_ = false;
  std::vector<Eigen::Vector3d> atGrasp_W_;
  geometry::Pose T_G_W_atGrasp_ = geometry::Pose::Identity();
  std::vector<double> weight_;
};

}  // namespace ofa::sim
