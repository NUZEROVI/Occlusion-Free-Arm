#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

#include "ofa/geometry/pose.h"
#include "ofa/geometry/sphere_mesh.h"
#include "ofa/perception/visibility.h"

using ofa::geometry::makeSphereMesh;
using ofa::geometry::TriangleMesh;
using ofa::perception::isInFrustum;
using ofa::perception::ObserverCamera;
using ofa::perception::sampleSurface;
using ofa::perception::selectReferencePoints;
using ofa::perception::SurfaceSample;

namespace {

const Eigen::Vector3d kEye(0.4, -1.2, 0.9);
const Eigen::Vector3d kUp(0.0, 0.0, 1.0);

ObserverCamera cameraLookingAt(const Eigen::Vector3d& target) {
  ObserverCamera cam;
  cam.T_W_C = ofa::geometry::lookAt(kEye, target, kUp);
  return cam;
}

TriangleMesh merged(const TriangleMesh& a, const TriangleMesh& b) {
  TriangleMesh out = a;
  const int offset = static_cast<int>(a.vertices.size());
  out.vertices.insert(out.vertices.end(), b.vertices.begin(), b.vertices.end());
  for (const auto& t : b.triangles) {
    out.triangles.push_back({t[0] + offset, t[1] + offset, t[2] + offset});
  }
  return out;
}

int countNear(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector3d& centre,
              double radius) {
  int n = 0;
  for (const auto& p : points) {
    n += (p - centre).norm() <= radius + 1e-9 ? 1 : 0;
  }
  return n;
}

}  // namespace

// From distance d a sphere of radius r shows a cap of (1 - r/d) / 2 of its area,
// whose centroid lies (r + r^2/d) / 2 from the centre towards the eye.
TEST(ReferencePoints, KeepTheCapFacingTheCamera) {
  const Eigen::Vector3d centre(-0.15, 0.45, 0.15);
  const double r = 0.15;
  const auto target = makeSphereMesh(centre, r, 12, 16);
  const auto samples = sampleSurface(target, 3000, 11);
  const auto cam = cameraLookingAt(centre);

  const auto kept = selectReferencePoints(cam, target, samples);

  const double d = (kEye - centre).norm();
  // Sampling noise is about 0.009 here; the facets add a little more.
  EXPECT_NEAR(static_cast<double>(kept.size()) / samples.size(), (1.0 - r / d) / 2.0, 0.03);

  // A facet that faces the eye may reach slightly past the true boundary, so
  // single points can lie a little behind the centre; their mean cannot.
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& p : kept) {
    centroid += p / static_cast<double>(kept.size());
  }
  const Eigen::Vector3d towardEye = (kEye - centre) / d;
  EXPECT_NEAR((centroid - centre).dot(towardEye), (r + r * r / d) / 2.0, 0.1 * r);

  std::size_t next = 0;
  for (const auto& p : kept) {
    while (next < samples.size() && samples[next].point != p) {
      ++next;
    }
    ASSERT_LT(next, samples.size()) << "kept points must be sample points, in order";
    ++next;
  }
}

// Seen from the eye the small sphere fits entirely behind the big one, yet half
// of it faces the camera: only the ray test removes it.
TEST(ReferencePoints, DropWhatAnotherPartOfTheTargetHides) {
  const Eigen::Vector3d dir = (Eigen::Vector3d(0.0, 0.5, 0.2) - kEye).normalized();
  const Eigen::Vector3d frontCentre = kEye + 1.0 * dir;
  const Eigen::Vector3d backCentre = kEye + 1.6 * dir;
  const double frontR = 0.15;
  const double backR = 0.08;  // seen under 0.05 rad, the front one under 0.15 rad

  const auto target = merged(makeSphereMesh(frontCentre, frontR, 10, 12),
                             makeSphereMesh(backCentre, backR, 10, 12));
  const auto samples = sampleSurface(target, 2000, 12);
  const auto cam = cameraLookingAt(frontCentre);

  int backFacing = 0;
  for (const SurfaceSample& s : samples) {
    if ((s.point - backCentre).norm() <= backR + 1e-9 && s.normal.dot(kEye - s.point) > 0.0) {
      ++backFacing;
    }
  }
  ASSERT_GT(backFacing, 50) << "the test needs back points that face the camera";

  const auto kept = selectReferencePoints(cam, target, samples);
  EXPECT_EQ(countNear(kept, backCentre, backR), 0);
  EXPECT_GT(countNear(kept, frontCentre, frontR), 0);
}

// A back sphere larger in view than the front one shows a ring around it.
TEST(ReferencePoints, KeepWhatSticksOutFromBehind) {
  const Eigen::Vector3d dir = (Eigen::Vector3d(0.0, 0.5, 0.2) - kEye).normalized();
  const Eigen::Vector3d frontCentre = kEye + 1.0 * dir;
  const Eigen::Vector3d backCentre = kEye + 1.6 * dir;
  const double backR = 0.4;  // seen under 0.25 rad, the front one under 0.15 rad

  const auto target = merged(makeSphereMesh(frontCentre, 0.15, 10, 12),
                             makeSphereMesh(backCentre, backR, 10, 12));
  const auto samples = sampleSurface(target, 2000, 13);
  auto cam = cameraLookingAt(frontCentre);
  cam.verticalFovRad = 1.2;  // wide enough for the whole back sphere

  int backFacing = 0;
  for (const SurfaceSample& s : samples) {
    if ((s.point - backCentre).norm() <= backR + 1e-9 && s.normal.dot(kEye - s.point) > 0.0) {
      ++backFacing;
    }
  }

  const int backKept = countNear(selectReferencePoints(cam, target, samples), backCentre, backR);
  EXPECT_GT(backKept, 0);
  EXPECT_LT(backKept, backFacing);
}

TEST(ReferencePoints, NoneWhenTheTargetIsBehindTheCamera) {
  const Eigen::Vector3d centre(-0.15, 0.45, 0.15);
  const auto target = makeSphereMesh(centre, 0.15, 12, 16);
  const auto samples = sampleSurface(target, 1000, 14);
  const auto cam = cameraLookingAt(kEye + (kEye - centre));

  EXPECT_TRUE(selectReferencePoints(cam, target, samples).empty());
}

TEST(ReferencePoints, OnlyThePartInsideANarrowFrustum) {
  const Eigen::Vector3d centre(-0.15, 0.45, 0.15);
  const auto target = makeSphereMesh(centre, 0.15, 10, 12);
  const auto samples = sampleSurface(target, 2000, 15);

  const auto wideCam = cameraLookingAt(centre);
  auto narrowCam = wideCam;
  narrowCam.verticalFovRad = 0.08;  // about half the sphere's angular size

  const auto wide = selectReferencePoints(wideCam, target, samples);
  const auto narrow = selectReferencePoints(narrowCam, target, samples);
  EXPECT_GT(narrow.size(), 0u);
  EXPECT_LT(narrow.size(), wide.size() / 2);
  for (const auto& p : narrow) {
    EXPECT_TRUE(isInFrustum(narrowCam, p));
  }
}
