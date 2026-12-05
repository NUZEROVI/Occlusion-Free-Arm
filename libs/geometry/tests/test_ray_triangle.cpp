#include <cmath>
#include <random>

#include <Eigen/Geometry>  // cross()
#include <gtest/gtest.h>

#include "ofa/geometry/ray_triangle.h"

using Eigen::Vector3d;
using ofa::geometry::intersectRayTriangle;

namespace {

// Right triangle in the plane z = 1; its front faces +Z.
const Vector3d kA(0.0, 0.0, 1.0);
const Vector3d kB(2.0, 0.0, 1.0);
const Vector3d kC(0.0, 2.0, 1.0);

std::optional<double> shootDown(double x, double y) {
  return intersectRayTriangle(Vector3d(x, y, 5.0), Vector3d(0.0, 0.0, -1.0), kA, kB, kC);
}

}  // namespace

TEST(RayTriangle, HitsTheInteriorAtTheRightDistance) {
  const auto t = shootDown(0.5, 0.7);
  ASSERT_TRUE(t.has_value());
  EXPECT_DOUBLE_EQ(*t, 4.0);
}

TEST(RayTriangle, MeasuresTInMultiplesOfTheDirection) {
  const auto t = intersectRayTriangle(Vector3d(0.5, 0.7, 5.0), Vector3d(0.0, 0.0, -8.0), kA, kB, kC);
  ASSERT_TRUE(t.has_value());
  EXPECT_DOUBLE_EQ(*t, 0.5);
}

TEST(RayTriangle, CountsBothFaces) {
  const auto fromBehind =
      intersectRayTriangle(Vector3d(0.5, 0.7, -3.0), Vector3d(0.0, 0.0, 1.0), kA, kB, kC);
  const auto reversedWinding =
      intersectRayTriangle(Vector3d(0.5, 0.7, 5.0), Vector3d(0.0, 0.0, -1.0), kA, kC, kB);
  ASSERT_TRUE(fromBehind.has_value());
  ASSERT_TRUE(reversedWinding.has_value());
  EXPECT_DOUBLE_EQ(*fromBehind, 4.0);
  EXPECT_DOUBLE_EQ(*reversedWinding, 4.0);
}

TEST(RayTriangle, MissesJustOutsideEachEdge) {
  const double e = 1e-9;
  EXPECT_FALSE(shootDown(0.5, -e).has_value());           // below edge AB: v < 0
  EXPECT_FALSE(shootDown(-e, 0.5).has_value());           // left of edge AC: u < 0
  EXPECT_FALSE(shootDown(1.0 + e, 1.0 + e).has_value());  // beyond edge BC: u + v > 1
}

TEST(RayTriangle, CountsEdgesAndCorners) {
  EXPECT_TRUE(shootDown(1.0, 0.0).has_value());  // on edge AB
  EXPECT_TRUE(shootDown(0.0, 1.0).has_value());  // on edge AC
  EXPECT_TRUE(shootDown(1.0, 1.0).has_value());  // on edge BC
  EXPECT_TRUE(shootDown(0.0, 0.0).has_value());  // corner A
  EXPECT_TRUE(shootDown(2.0, 0.0).has_value());  // corner B
}

TEST(RayTriangle, NoGapAlongASharedDiagonal) {
  // Square [0, 1]^2 at z = 0 split along its diagonal, like one membrane cell.
  const Vector3d a(0, 0, 0), b(1, 0, 0), c(1, 1, 0), d(0, 1, 0);
  for (double s = 0.0; s <= 1.0; s += 0.125) {
    const Vector3d origin(s, s, 1.0);
    const Vector3d down(0.0, 0.0, -1.0);
    const bool hit = intersectRayTriangle(origin, down, a, b, c).has_value() ||
                     intersectRayTriangle(origin, down, a, c, d).has_value();
    EXPECT_TRUE(hit) << "leak at (" << s << ", " << s << ")";
  }
}

TEST(RayTriangle, IgnoresHitsAtOrBehindTheOrigin) {
  const Vector3d down(0.0, 0.0, -1.0);
  EXPECT_FALSE(intersectRayTriangle(Vector3d(0.5, 0.7, 0.0), down, kA, kB, kC).has_value());
  EXPECT_FALSE(intersectRayTriangle(Vector3d(0.5, 0.7, 1.0), down, kA, kB, kC).has_value());
}

TEST(RayTriangle, RayInThePlaneMisses) {
  EXPECT_FALSE(
      intersectRayTriangle(Vector3d(-1.0, 0.5, 1.0), Vector3d(1.0, 0.0, 0.0), kA, kB, kC).has_value());
}

TEST(RayTriangle, TriangleWithoutAreaNeverHits) {
  const Vector3d p(0, 0, 0), q(1, 1, 0), r(2, 2, 0);  // collinear
  EXPECT_FALSE(
      intersectRayTriangle(Vector3d(1.0, 1.0, 1.0), Vector3d(0.0, 0.0, -1.0), p, q, r).has_value());
}

// Checks against a second method: intersect the plane, then test the hit point
// with signed areas. Rays are aimed near the triangle so both outcomes occur.
TEST(RayTriangle, AgreesWithPlaneIntersectionOnRandomRays) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> coord(-1.0, 1.0);
  const auto randomPoint = [&] { return Vector3d(coord(rng), coord(rng), coord(rng)); };

  int hits = 0;
  int misses = 0;
  for (int k = 0; k < 2000; ++k) {
    const Vector3d a = randomPoint(), b = randomPoint(), c = randomPoint();
    const Vector3d n = (b - a).cross(c - a);
    if (n.norm() < 0.05) {
      continue;  // nearly degenerate: the reference method is unreliable there
    }
    const Vector3d origin = 3.0 * randomPoint();
    const Vector3d aim = (a + b + c) / 3.0 + 0.8 * randomPoint();
    const Vector3d dir = aim - origin;
    if (std::abs(n.normalized().dot(dir.normalized())) < 0.05) {
      continue;  // grazing: both methods are ill-conditioned
    }

    const double tPlane = n.dot(a - origin) / n.dot(dir);
    const Vector3d x = origin + tPlane * dir;
    const double sideAB = n.dot((b - a).cross(x - a));
    const double sideBC = n.dot((c - b).cross(x - b));
    const double sideCA = n.dot((a - c).cross(x - c));
    const double margin = 1e-9 * n.squaredNorm();
    const bool inside = sideAB > margin && sideBC > margin && sideCA > margin;
    const bool outside = sideAB < -margin || sideBC < -margin || sideCA < -margin;
    if (!inside && !outside) {
      continue;  // on an edge within rounding: either answer is acceptable
    }
    const bool expected = inside && tPlane > 1e-9;

    const auto t = intersectRayTriangle(origin, dir, a, b, c);
    ASSERT_EQ(t.has_value(), expected) << "case " << k;
    if (expected) {
      EXPECT_NEAR(*t, tPlane, 1e-9 * (1.0 + tPlane)) << "case " << k;
      ++hits;
    } else {
      ++misses;
    }
  }
  EXPECT_GT(hits, 200);  // the comparison exercised both outcomes
  EXPECT_GT(misses, 200);
}
