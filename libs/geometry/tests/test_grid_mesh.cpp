#include <algorithm>
#include <array>
#include <map>
#include <utility>

#include <Eigen/Geometry>  // cross()
#include <gtest/gtest.h>

#include "ofa/geometry/grid_mesh.h"

using ofa::geometry::GridSpec;
using ofa::geometry::gridIndex;
using ofa::geometry::makeGridMesh;
using ofa::geometry::TriangleMesh;

namespace {

// 4 x 3 vertices; unequal spacing (0.3 m along U, 0.2 m along V) exposes
// swapped indices.
GridSpec makeFlatSpec() {
  GridSpec spec;
  spec.origin = Eigen::Vector3d(1.0, 2.0, 3.0);
  spec.sideU = Eigen::Vector3d(0.9, 0.0, 0.0);
  spec.sideV = Eigen::Vector3d(0.0, 0.4, 0.0);
  spec.countU = 4;
  spec.countV = 3;
  return spec;
}

// Front faces +X instead of +Z.
GridSpec makeUprightSpec() {
  GridSpec spec = makeFlatSpec();
  spec.sideU = Eigen::Vector3d(0.0, 0.9, 0.0);
  spec.sideV = Eigen::Vector3d(0.0, 0.0, 0.4);
  return spec;
}

// Length is twice the triangle area.
Eigen::Vector3d areaNormal(const TriangleMesh& m, const std::array<int, 3>& t) {
  const Eigen::Vector3d& p0 = m.vertices.at(t[0]);
  const Eigen::Vector3d& p1 = m.vertices.at(t[1]);
  const Eigen::Vector3d& p2 = m.vertices.at(t[2]);
  return (p1 - p0).cross(p2 - p0);
}

// Triangles per edge, keyed by (smaller index, larger index).
std::map<std::pair<int, int>, int> trianglesPerEdge(const TriangleMesh& m) {
  std::map<std::pair<int, int>, int> counts;
  for (const auto& t : m.triangles) {
    for (int k = 0; k < 3; ++k) {
      const int a = t[k];
      const int b = t[(k + 1) % 3];
      ++counts[{std::min(a, b), std::max(a, b)}];
    }
  }
  return counts;
}

}  // namespace

TEST(GridMesh, VerticesFollowGridIndexOrder) {
  const GridSpec spec = makeFlatSpec();
  const TriangleMesh m = makeGridMesh(spec);

  ASSERT_EQ(m.vertices.size(), 12u);
  for (int j = 0; j < spec.countV; ++j) {
    for (int i = 0; i < spec.countU; ++i) {
      const Eigen::Vector3d expected = spec.origin + Eigen::Vector3d(0.3 * i, 0.2 * j, 0.0);
      const Eigen::Vector3d& actual = m.vertices[gridIndex(i, j, spec.countU)];
      EXPECT_NEAR((actual - expected).norm(), 0.0, 1e-12)
          << "vertex (" << i << ", " << j << ") is at " << actual.transpose();
    }
  }
}

TEST(GridMesh, CountsMatchTheGrid) {
  const TriangleMesh m = makeGridMesh(makeFlatSpec());

  EXPECT_EQ(m.vertices.size(), 12u);
  EXPECT_EQ(m.triangles.size(), 12u);  // 3 x 2 cells, 2 each
}

TEST(GridMesh, TriangleIndicesAreValid) {
  const TriangleMesh m = makeGridMesh(makeFlatSpec());
  const int n = static_cast<int>(m.vertices.size());

  ASSERT_FALSE(m.triangles.empty());
  for (const auto& t : m.triangles) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_GE(t[k], 0);
      EXPECT_LT(t[k], n);
    }
    EXPECT_NE(t[0], t[1]);
    EXPECT_NE(t[1], t[2]);
    EXPECT_NE(t[2], t[0]);
  }
}

TEST(GridMesh, AllTrianglesFaceTheFront) {
  const std::array<GridSpec, 2> specs = {makeFlatSpec(), makeUprightSpec()};
  for (const GridSpec& spec : specs) {
    SCOPED_TRACE(&spec == &specs[0] ? "flat grid" : "upright grid");
    const TriangleMesh m = makeGridMesh(spec);
    const Eigen::Vector3d front = spec.sideU.cross(spec.sideV);

    ASSERT_FALSE(m.triangles.empty());
    for (const auto& t : m.triangles) {
      EXPECT_GT(areaNormal(m, t).dot(front), 0.0)
          << "triangle " << t[0] << " " << t[1] << " " << t[2];
    }
  }
}

TEST(GridMesh, TrianglesCoverTheRectangle) {
  const GridSpec spec = makeFlatSpec();
  const TriangleMesh m = makeGridMesh(spec);

  ASSERT_FALSE(m.triangles.empty());
  double area = 0.0;
  for (const auto& t : m.triangles) {
    area += 0.5 * areaNormal(m, t).norm();
  }
  EXPECT_NEAR(area, 0.36, 1e-12);  // 0.9 m x 0.4 m
}

// Boundary edges belong to one triangle, interior edges to two.
TEST(GridMesh, EdgesAreSharedLikeAGrid) {
  const auto counts = trianglesPerEdge(makeGridMesh(makeFlatSpec()));

  int boundary = 0;
  int interior = 0;
  for (const auto& [edge, triangles] : counts) {
    if (triangles == 1) {
      ++boundary;
    } else if (triangles == 2) {
      ++interior;
    } else {
      ADD_FAILURE() << "edge " << edge.first << "-" << edge.second << " is in "
                    << triangles << " triangles";
    }
  }
  EXPECT_EQ(counts.size(), 23u);  // 9 along U + 8 along V + 6 diagonals
  EXPECT_EQ(boundary, 10);        // 3 + 2 + 3 + 2 around the outside
  EXPECT_EQ(interior, 13);
}
