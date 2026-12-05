#pragma once

#include <Eigen/Core>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::geometry {

// Vertex (i, j) is at origin + i / (countU - 1) * sideU + j / (countV - 1) * sideV.
struct GridSpec {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d sideU = Eigen::Vector3d::UnitX();
  Eigen::Vector3d sideV = Eigen::Vector3d::UnitY();
  int countU = 2;  // >= 2
  int countV = 2;  // >= 2
};

inline int gridIndex(int i, int j, int countU) { return i + j * countU; }

// Vertices in gridIndex order; two triangles per cell, counter-clockwise seen
// from the side that sideU x sideV points to.
TriangleMesh makeGridMesh(const GridSpec& spec);

}  // namespace ofa::geometry
