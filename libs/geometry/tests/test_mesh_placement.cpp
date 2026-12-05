#include <cmath>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "ofa/geometry/mesh_placement.h"

using Eigen::AngleAxisd;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using ofa::geometry::placeUpright;
using ofa::geometry::TriangleMesh;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1e-12;
const Vector3d kBase(-0.15, 0.45, 0.0);

// Tetrahedron with edges of 2, 3 and 1 along x, y and z from (1, 1, 1), faces
// pointing outward, plus one inner vertex that no face uses.
TriangleMesh tetrahedron() {
  TriangleMesh mesh;
  mesh.vertices = {{1, 1, 1}, {3, 1, 1}, {1, 4, 1}, {1, 1, 2}, {1.5, 1.5, 1.2}};
  mesh.triangles = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
  return mesh;
}

Eigen::AlignedBox3d bounds(const TriangleMesh& mesh) {
  Eigen::AlignedBox3d box;
  for (const Vector3d& v : mesh.vertices) {
    box.extend(v);
  }
  return box;
}

// Positive when the faces point outward (divergence theorem).
double signedVolume(const TriangleMesh& mesh) {
  double sum = 0.0;
  for (const auto& t : mesh.triangles) {
    sum += mesh.vertices[t[0]].dot(mesh.vertices[t[1]].cross(mesh.vertices[t[2]]));
  }
  return sum / 6.0;
}

Matrix3d yUpToZUp() { return AngleAxisd(kPi / 2, Vector3d::UnitX()).toRotationMatrix(); }

}  // namespace

TEST(PlaceUpright, BottomCentreLandsOnTheBaseAndHeightIsAsAsked) {
  const TriangleMesh placed = placeUpright(tetrahedron(), Matrix3d::Identity(), 0.3, kBase);

  const Eigen::AlignedBox3d box = bounds(placed);
  EXPECT_NEAR(box.min().z(), kBase.z(), kTol);
  EXPECT_NEAR(box.sizes().z(), 0.3, kTol);
  EXPECT_NEAR(box.center().x(), kBase.x(), kTol);
  EXPECT_NEAR(box.center().y(), kBase.y(), kTol);
}

TEST(PlaceUpright, ScalesEveryDirectionAlike) {
  const TriangleMesh mesh = tetrahedron();
  const TriangleMesh placed = placeUpright(mesh, Matrix3d::Identity(), 0.3, kBase);

  // Height 1 becomes 0.3, so every distance shrinks by the same 0.3.
  for (int i = 0; i < 5; ++i) {
    for (int j = i + 1; j < 5; ++j) {
      EXPECT_NEAR((placed.vertices[j] - placed.vertices[i]).norm(),
                  0.3 * (mesh.vertices[j] - mesh.vertices[i]).norm(), kTol)
          << "vertices " << i << " and " << j;
    }
  }
}

TEST(PlaceUpright, MeasuresTheHeightAfterRotating) {
  // y spans 3, so after +Y becomes +Z the scale is 0.3 / 3; x spans 2 and z
  // spans 1, and z becomes -Y.
  const TriangleMesh placed = placeUpright(tetrahedron(), yUpToZUp(), 0.3, kBase);

  const Eigen::AlignedBox3d box = bounds(placed);
  EXPECT_NEAR(box.sizes().x(), 0.2, kTol);
  EXPECT_NEAR(box.sizes().y(), 0.1, kTol);
  EXPECT_NEAR(box.sizes().z(), 0.3, kTol);
  EXPECT_NEAR(box.min().z(), kBase.z(), kTol);
}

TEST(PlaceUpright, RotatesBeforeScaling) {
  // Vertex 2 is the top of the tetrahedron once +Y is up; vertex 3, on the
  // +Z side before, ends up on the -Y side.
  const TriangleMesh placed = placeUpright(tetrahedron(), yUpToZUp(), 0.3, kBase);

  EXPECT_NEAR(placed.vertices[2].z(), kBase.z() + 0.3, kTol);
  EXPECT_NEAR(placed.vertices[3].y(), kBase.y() - 0.05, kTol);
}

TEST(PlaceUpright, KeepsTrianglesAndOutwardFacing) {
  const TriangleMesh mesh = tetrahedron();
  const Matrix3d R = AngleAxisd(2.3, Vector3d::UnitZ()).toRotationMatrix() * yUpToZUp();

  const TriangleMesh placed = placeUpright(mesh, R, 0.3, kBase);

  EXPECT_EQ(placed.triangles, mesh.triangles);
  ASSERT_GT(signedVolume(mesh), 0.0);
  EXPECT_GT(signedVolume(placed), 0.0);
}
