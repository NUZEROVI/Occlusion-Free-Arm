#pragma once

#include <Eigen/Core>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::geometry {

// Rotates `mesh` by R, scales it uniformly so that the bounding box of its
// vertices is `height` tall along +Z, and moves it so that the centre of the
// box's bottom face lands on `baseCentre`. The box covers every vertex, used by
// a triangle or not. Triangles are copied unchanged, so a rotation (det R = +1)
// keeps them facing the same way. Requires height > 0 and a mesh that is not
// flat along +Z after the rotation.
TriangleMesh placeUpright(const TriangleMesh& mesh, const Eigen::Matrix3d& R, double height,
                          const Eigen::Vector3d& baseCentre);

}  // namespace ofa::geometry
