#include "ofa/geometry/sphere_mesh.h"

#include <cassert>
#include <cmath>

namespace ofa::geometry {

namespace {

constexpr double kPi = 3.14159265358979323846;  // M_PI is not standard C++

}  // namespace

TriangleMesh makeSphereMesh(const Eigen::Vector3d& centre, double radius, int rings, int segments) {
  assert(rings >= 2 && segments >= 3 && radius > 0.0);

  TriangleMesh mesh;
  mesh.vertices.reserve(2 + (rings - 1) * segments);
  mesh.vertices.push_back(centre + Eigen::Vector3d(0.0, 0.0, radius));
  for (int i = 1; i < rings; ++i) {
    const double polar = kPi * i / rings;  // from +Z
    for (int j = 0; j < segments; ++j) {
      const double azimuth = 2.0 * kPi * j / segments;
      mesh.vertices.push_back(centre + radius * Eigen::Vector3d(std::sin(polar) * std::cos(azimuth),
                                                                std::sin(polar) * std::sin(azimuth),
                                                                std::cos(polar)));
    }
  }
  mesh.vertices.push_back(centre - Eigen::Vector3d(0.0, 0.0, radius));

  const int north = 0;
  const int south = static_cast<int>(mesh.vertices.size()) - 1;
  // Vertex j on circle i (1 = nearest the north pole); j wraps at the seam.
  const auto at = [segments](int i, int j) { return 1 + (i - 1) * segments + j % segments; };

  mesh.triangles.reserve(2 * segments * (rings - 1));
  for (int j = 0; j < segments; ++j) {
    mesh.triangles.push_back({north, at(1, j), at(1, j + 1)});
  }
  for (int i = 1; i + 1 < rings; ++i) {
    for (int j = 0; j < segments; ++j) {
      // Upper circle i, lower circle i + 1; seen from outside, j grows to the right.
      const int upperLeft = at(i, j);
      const int upperRight = at(i, j + 1);
      const int lowerRight = at(i + 1, j + 1);
      const int lowerLeft = at(i + 1, j);
      mesh.triangles.push_back({upperLeft, lowerLeft, lowerRight});
      mesh.triangles.push_back({upperLeft, lowerRight, upperRight});
    }
  }
  for (int j = 0; j < segments; ++j) {
    mesh.triangles.push_back({south, at(rings - 1, j + 1), at(rings - 1, j)});
  }
  return mesh;
}

}  // namespace ofa::geometry
