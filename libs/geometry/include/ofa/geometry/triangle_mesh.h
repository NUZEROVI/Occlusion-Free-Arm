#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>

namespace ofa::geometry {

// Mesh data exchanged between modules (sim, perception, viz).
struct TriangleMesh {
  std::vector<Eigen::Vector3d> vertices;
  std::vector<std::array<int, 3>> triangles;  // counter-clockwise seen from the front
};

}  // namespace ofa::geometry
