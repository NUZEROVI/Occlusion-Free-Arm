#include "ofa/perception/surface_samples.h"

#include <cmath>
#include <random>

#include <Eigen/Geometry>

namespace ofa::perception {

std::vector<SurfaceSample> sampleSurface(const geometry::TriangleMesh& mesh, int count,
                                         unsigned seed) {
  std::vector<SurfaceSample> samples;
  if (count <= 0 || mesh.triangles.empty()) {
    return samples;
  }

  std::vector<double> areas;
  areas.reserve(mesh.triangles.size());
  double totalArea = 0.0;
  for (const auto& t : mesh.triangles) {
    const Eigen::Vector3d& a = mesh.vertices[t[0]];
    areas.push_back(0.5 * (mesh.vertices[t[1]] - a).cross(mesh.vertices[t[2]] - a).norm());
    totalArea += areas.back();
  }
  if (totalArea <= 0.0) {
    return samples;  // discrete_distribution needs a positive total weight
  }

  std::mt19937 rng(seed);
  std::discrete_distribution<int> pickTriangle(areas.begin(), areas.end());
  std::uniform_real_distribution<double> unit(0.0, 1.0);

  samples.reserve(count);
  for (int k = 0; k < count; ++k) {
    const auto& t = mesh.triangles[pickTriangle(rng)];
    const Eigen::Vector3d& a = mesh.vertices[t[0]];
    const Eigen::Vector3d& b = mesh.vertices[t[1]];
    const Eigen::Vector3d& c = mesh.vertices[t[2]];

    // sqrt keeps the density uniform: without it, points crowd towards a.
    const double s = std::sqrt(unit(rng));
    const double r = unit(rng);
    const Eigen::Vector3d point = (1.0 - s) * a + s * (1.0 - r) * b + s * r * c;
    const Eigen::Vector3d normal = (b - a).cross(c - a).normalized();
    samples.push_back({point, normal});
  }
  return samples;
}

}  // namespace ofa::perception
