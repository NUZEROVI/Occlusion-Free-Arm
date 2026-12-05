#pragma once

#include <optional>

#include <Eigen/Core>

namespace ofa::geometry {

// Moller-Trumbore, both faces count. Returns the t > 0 at which
// origin + t * direction meets triangle (a, b, c), edges and corners included.
// Returns nothing if the ray misses, meets it at or behind the origin, runs
// parallel to its plane, or the triangle has no area. `direction` need not be
// unit length; t is measured in multiples of it.
std::optional<double> intersectRayTriangle(const Eigen::Vector3d& origin,
                                           const Eigen::Vector3d& direction,
                                           const Eigen::Vector3d& a,
                                           const Eigen::Vector3d& b,
                                           const Eigen::Vector3d& c);

}  // namespace ofa::geometry
