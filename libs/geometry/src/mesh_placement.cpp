#include "ofa/geometry/mesh_placement.h"

#include <cassert>
#include <cmath>

#include <Eigen/Geometry>  // AlignedBox

namespace ofa::geometry {

TriangleMesh placeUpright(const TriangleMesh& mesh, const Eigen::Matrix3d& R, double height,
                          const Eigen::Vector3d& baseCentre) {
  assert(std::abs(R.determinant() - 1.0) < 1e-9);
  assert(height > 0.0);

  TriangleMesh placed;
  placed.triangles = mesh.triangles;
  placed.vertices.reserve(mesh.vertices.size());
  Eigen::AlignedBox3d box;
  for (const Eigen::Vector3d& v : mesh.vertices) {
    placed.vertices.push_back(R * v);
    box.extend(placed.vertices.back());
  }
  assert(box.sizes().z() > 0.0);

  // Scaling about the bottom centre leaves it in place, so one translation
  // then puts it on baseCentre.
  const double scale = height / box.sizes().z();
  const Eigen::Vector3d bottomCentre(box.center().x(), box.center().y(), box.min().z());
  for (Eigen::Vector3d& v : placed.vertices) {
    v = baseCentre + scale * (v - bottomCentre);
  }
  return placed;
}

}  // namespace ofa::geometry
