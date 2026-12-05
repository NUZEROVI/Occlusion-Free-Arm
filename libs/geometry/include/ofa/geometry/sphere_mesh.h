#pragma once

#include <Eigen/Core>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::geometry {

// Closed UV sphere with poles on the +Z / -Z axis through `centre`.
// `rings` bands from pole to pole (>= 2), `segments` around the axis (>= 3).
// Vertices: north pole, then rings - 1 circles from north to south with
// `segments` vertices each (longitude 0 first, counter-clockwise seen from +Z),
// then the south pole. Triangles are counter-clockwise seen from outside.
TriangleMesh makeSphereMesh(const Eigen::Vector3d& centre, double radius, int rings, int segments);

}  // namespace ofa::geometry
