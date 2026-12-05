#include <cmath>
#include <map>
#include <utility>

#include <Eigen/Geometry>  // cross()
#include <gtest/gtest.h>

#include "ofa/geometry/sphere_mesh.h"

using Eigen::Vector3d;
using ofa::geometry::makeSphereMesh;
using ofa::geometry::TriangleMesh;

namespace {

constexpr double kPi = 3.14159265358979323846;
const Vector3d kCentre(-0.15, 0.45, 0.15);
constexpr double kRadius = 0.15;
constexpr int kRings = 8;
constexpr int kSegments = 12;

TriangleMesh sphere() { return makeSphereMesh(kCentre, kRadius, kRings, kSegments); }

Vector3d corner(const TriangleMesh& mesh, int triangle, int k) {
  return mesh.vertices.at(mesh.triangles.at(triangle)[k]);
}

// Twice the area, along the normal given by the winding.
Vector3d areaNormal(const TriangleMesh& mesh, int triangle) {
  const Vector3d a = corner(mesh, triangle, 0);
  return (corner(mesh, triangle, 1) - a).cross(corner(mesh, triangle, 2) - a);
}

std::map<std::pair<int, int>, int> trianglesPerEdge(const TriangleMesh& mesh) {
  std::map<std::pair<int, int>, int> count;
  for (const auto& t : mesh.triangles) {
    for (int k = 0; k < 3; ++k) {
      const int i = t[k];
      const int j = t[(k + 1) % 3];
      ++count[{std::min(i, j), std::max(i, j)}];
    }
  }
  return count;
}

}  // namespace

TEST(SphereMesh, CountsMatchRingsAndSegments) {
  const TriangleMesh mesh = sphere();
  EXPECT_EQ(mesh.vertices.size(), 2u + (kRings - 1) * kSegments);  // 86
  EXPECT_EQ(mesh.triangles.size(), 2u * kSegments * (kRings - 1));  // 168
}

TEST(SphereMesh, VerticesFollowTheDocumentedOrder) {
  const TriangleMesh mesh = sphere();
  EXPECT_TRUE(mesh.vertices.front().isApprox(kCentre + Vector3d(0, 0, kRadius)));
  EXPECT_TRUE(mesh.vertices.back().isApprox(kCentre - Vector3d(0, 0, kRadius)));
  // Circle 1, longitude 0, then a quarter turn counter-clockwise seen from +Z.
  const double polar = kPi / kRings;
  const Vector3d first = mesh.vertices.at(1) - kCentre;
  const Vector3d quarter = mesh.vertices.at(1 + kSegments / 4) - kCentre;
  EXPECT_NEAR(first.x(), kRadius * std::sin(polar), 1e-12);
  EXPECT_NEAR(first.y(), 0.0, 1e-12);
  EXPECT_NEAR(quarter.x(), 0.0, 1e-12);
  EXPECT_NEAR(quarter.y(), kRadius * std::sin(polar), 1e-12);
}

TEST(SphereMesh, AllVerticesLieOnTheSphere) {
  for (const Vector3d& v : sphere().vertices) {
    EXPECT_NEAR((v - kCentre).norm(), kRadius, 1e-12);
  }
}

TEST(SphereMesh, EveryTriangleFacesOutward) {
  const TriangleMesh mesh = sphere();
  for (int t = 0; t < static_cast<int>(mesh.triangles.size()); ++t) {
    const Vector3d centroid =
        (corner(mesh, t, 0) + corner(mesh, t, 1) + corner(mesh, t, 2)) / 3.0;
    EXPECT_GT(areaNormal(mesh, t).dot(centroid - kCentre), 0.0) << "triangle " << t;
  }
}

TEST(SphereMesh, IsClosedEveryEdgeSharedByTwoTriangles) {
  const TriangleMesh mesh = sphere();
  const auto edges = trianglesPerEdge(mesh);
  for (const auto& [edge, count] : edges) {
    EXPECT_EQ(count, 2) << "edge " << edge.first << "-" << edge.second;
  }
  // Euler characteristic of a sphere: V - E + F = 2.
  const int v = static_cast<int>(mesh.vertices.size());
  const int e = static_cast<int>(edges.size());
  const int f = static_cast<int>(mesh.triangles.size());
  EXPECT_EQ(v - e + f, 2);
}

// Divergence theorem: sum of (a . (b x c)) / 6 is the enclosed volume, positive
// only when every triangle is wound outward. Area and volume approach those of
// the true sphere from below as the mesh gets finer.
TEST(SphereMesh, AreaAndVolumeApproachTheTrueSphere) {
  const TriangleMesh mesh = makeSphereMesh(kCentre, kRadius, 32, 48);
  double area = 0.0;
  double volume = 0.0;
  for (int t = 0; t < static_cast<int>(mesh.triangles.size()); ++t) {
    area += 0.5 * areaNormal(mesh, t).norm();
    const Vector3d a = corner(mesh, t, 0) - kCentre;
    const Vector3d b = corner(mesh, t, 1) - kCentre;
    const Vector3d c = corner(mesh, t, 2) - kCentre;
    volume += a.dot(b.cross(c)) / 6.0;
  }
  const double trueArea = 4.0 * kPi * kRadius * kRadius;
  const double trueVolume = 4.0 / 3.0 * kPi * kRadius * kRadius * kRadius;
  EXPECT_LT(area, trueArea);
  EXPECT_GT(area, 0.99 * trueArea);
  EXPECT_LT(volume, trueVolume);
  EXPECT_GT(volume, 0.98 * trueVolume);
}
