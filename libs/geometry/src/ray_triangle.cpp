#include "ofa/geometry/ray_triangle.h"

#include <cmath>

#include <Eigen/Geometry>

namespace ofa::geometry {

namespace {

// det is a triple product, so it is compared against the product of the three
// lengths: the test then does not depend on the scene's scale.
constexpr double kParallelTolerance = 1e-12;

}  // namespace

std::optional<double> intersectRayTriangle(const Eigen::Vector3d& origin,
                                           const Eigen::Vector3d& direction,
                                           const Eigen::Vector3d& a,
                                           const Eigen::Vector3d& b,
                                           const Eigen::Vector3d& c) {
  // Solve origin + t * direction = a + u * e1 + v * e2 by Cramer's rule.
  const Eigen::Vector3d e1 = b - a;
  const Eigen::Vector3d e2 = c - a;
  const Eigen::Vector3d p = direction.cross(e2);
  const double det = e1.dot(p);
  if (std::abs(det) <= kParallelTolerance * direction.norm() * e1.norm() * e2.norm()) {
    return std::nullopt;
  }
  const double invDet = 1.0 / det;

  const Eigen::Vector3d s = origin - a;
  const double u = s.dot(p) * invDet;
  if (u < 0.0 || u > 1.0) {
    return std::nullopt;
  }

  const Eigen::Vector3d q = s.cross(e1);
  const double v = direction.dot(q) * invDet;
  if (v < 0.0 || u + v > 1.0) {
    return std::nullopt;
  }

  const double t = e2.dot(q) * invDet;
  if (t <= 0.0) {
    return std::nullopt;
  }
  return t;
}

}  // namespace ofa::geometry
