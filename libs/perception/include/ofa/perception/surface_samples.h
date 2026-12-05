#pragma once

#include <vector>

#include <Eigen/Core>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::perception {

struct SurfaceSample {
  Eigen::Vector3d point;
  Eigen::Vector3d normal;  // unit length, on the front side of its triangle
};

// `count` points spread uniformly over the surface: each picks a triangle with
// probability proportional to its area, then a uniform point inside it
// (Osada et al. 2002). The same seed gives the same points with the same
// standard library. Triangles without area are never picked.
std::vector<SurfaceSample> sampleSurface(const geometry::TriangleMesh& mesh, int count,
                                         unsigned seed);

}  // namespace ofa::perception
