#include <vector>

#include <Eigen/Geometry>  // cross()
#include <gtest/gtest.h>

#include "ofa/geometry/sphere_mesh.h"
#include "ofa/perception/surface_samples.h"

using ofa::geometry::TriangleMesh;
using ofa::perception::sampleSurface;
using ofa::perception::SurfaceSample;

namespace {

// Right triangle (0,0,0), (1,0,0), (0,1,0), counter-clockwise seen from +Z.
TriangleMesh unitTriangle() {
  TriangleMesh mesh;
  mesh.vertices = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
  mesh.triangles = {{0, 1, 2}};
  return mesh;
}

double fraction(const std::vector<SurfaceSample>& samples, bool (*inRegion)(const Eigen::Vector3d&)) {
  int n = 0;
  for (const auto& s : samples) {
    n += inRegion(s.point) ? 1 : 0;
  }
  return static_cast<double>(n) / samples.size();
}

}  // namespace

TEST(SampleSurface, GivesTheRequestedCountOnTheTriangle) {
  const auto samples = sampleSurface(unitTriangle(), 500, 1);
  ASSERT_EQ(samples.size(), 500u);
  for (const auto& s : samples) {
    EXPECT_EQ(s.point.z(), 0.0);
    EXPECT_GE(s.point.x(), 0.0);
    EXPECT_GE(s.point.y(), 0.0);
    EXPECT_LE(s.point.x() + s.point.y(), 1.0 + 1e-12);
  }
}

TEST(SampleSurface, SameSeedSamePointsOtherSeedOtherPoints) {
  const auto mesh = ofa::geometry::makeSphereMesh({0.0, 0.0, 0.0}, 1.0, 6, 8);
  const auto first = sampleSurface(mesh, 50, 3);
  const auto again = sampleSurface(mesh, 50, 3);
  const auto other = sampleSurface(mesh, 50, 4);

  int same = 0;
  for (int k = 0; k < 50; ++k) {
    EXPECT_EQ(first[k].point, again[k].point) << "sample " << k;
    same += first[k].point == other[k].point ? 1 : 0;
  }
  EXPECT_EQ(same, 0);
}

// The four triangles cut by the edge midpoints have equal area, so each should
// get a quarter of the points. Without the sqrt, half of them land in the corner
// at the first vertex.
TEST(SampleSurface, UniformInsideATriangle) {
  const auto samples = sampleSurface(unitTriangle(), 8000, 5);
  // Binomial standard deviation for p = 1/4, n = 8000 is about 0.005.
  constexpr double kTol = 0.02;

  EXPECT_NEAR(fraction(samples, [](const Eigen::Vector3d& p) { return p.x() + p.y() < 0.5; }),
              0.25, kTol) << "corner at (0, 0)";
  EXPECT_NEAR(fraction(samples, [](const Eigen::Vector3d& p) { return p.x() > 0.5; }),
              0.25, kTol) << "corner at (1, 0)";
  EXPECT_NEAR(fraction(samples, [](const Eigen::Vector3d& p) { return p.y() > 0.5; }),
              0.25, kTol) << "corner at (0, 1)";
}

// Two separate triangles with areas 1 and 3: by count each would get half.
TEST(SampleSurface, SpreadsByAreaNotByTriangleCount) {
  TriangleMesh mesh;
  mesh.vertices = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
                   {10.0, 0.0, 0.0}, {13.0, 0.0, 0.0}, {10.0, 2.0, 0.0}};
  mesh.triangles = {{0, 1, 2}, {3, 4, 5}};

  const auto samples = sampleSurface(mesh, 8000, 6);
  EXPECT_NEAR(fraction(samples, [](const Eigen::Vector3d& p) { return p.x() < 5.0; }), 0.25,
              0.02);
}

TEST(SampleSurface, NeverPicksATriangleWithoutArea) {
  TriangleMesh mesh = unitTriangle();
  mesh.vertices.push_back({10.0, 0.0, 0.0});
  mesh.vertices.push_back({11.0, 0.0, 0.0});
  mesh.vertices.push_back({12.0, 0.0, 0.0});
  mesh.triangles.push_back({3, 4, 5});  // collinear

  for (const auto& s : sampleSurface(mesh, 1000, 7)) {
    ASSERT_LE(s.point.x(), 1.0);
    ASSERT_TRUE(s.normal.allFinite());
  }
}

TEST(SampleSurface, NormalsAreUnitAndPointOutOfTheSphere) {
  const Eigen::Vector3d centre(-0.15, 0.45, 0.15);
  const auto mesh = ofa::geometry::makeSphereMesh(centre, 0.15, 8, 12);

  for (const auto& s : sampleSurface(mesh, 500, 8)) {
    EXPECT_NEAR(s.normal.norm(), 1.0, 1e-12);
    EXPECT_GT(s.normal.dot(s.point - centre), 0.0);
  }
}

TEST(SampleSurface, NothingToSampleGivesNoSamples) {
  EXPECT_TRUE(sampleSurface(unitTriangle(), 0, 1).empty());
  EXPECT_TRUE(sampleSurface(TriangleMesh{}, 10, 1).empty());

  TriangleMesh flat;
  flat.vertices = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  flat.triangles = {{0, 1, 2}};
  EXPECT_TRUE(sampleSurface(flat, 10, 1).empty());
}
