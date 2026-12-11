#include <cmath>
#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

#include "ofa/perception/observer_camera.h"

using ofa::perception::frustumCornersWorld;
using ofa::perception::isInFrustum;
using ofa::perception::ObserverCamera;

namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;

void expectVecNear(const Eigen::Vector3d& actual,
                   const Eigen::Vector3d& expected,
                   double tol = kTol) {
  EXPECT_NEAR(actual.x(), expected.x(), tol);
  EXPECT_NEAR(actual.y(), expected.y(), tol);
  EXPECT_NEAR(actual.z(), expected.z(), tol);
}

// tan(45 deg) = 1: on the near plane, half-height 1 and half-width 2.
ObserverCamera makeSimpleCamera() {
  ObserverCamera cam;
  cam.verticalFovRad = kPi / 2.0;
  cam.aspect = 2.0;
  cam.nearDist = 1.0;
  cam.farDist = 3.0;
  return cam;
}

}  // namespace

TEST(FrustumCorners, IdentityPoseNearPlane) {
  const auto corners_W = frustumCornersWorld(makeSimpleCamera());

  {
    SCOPED_TRACE("near top-left");
    expectVecNear(corners_W[0], {-2.0, -1.0, 1.0});
  }
  {
    SCOPED_TRACE("near top-right");
    expectVecNear(corners_W[1], {2.0, -1.0, 1.0});
  }
  {
    SCOPED_TRACE("near bottom-right");
    expectVecNear(corners_W[2], {2.0, 1.0, 1.0});
  }
  {
    SCOPED_TRACE("near bottom-left");
    expectVecNear(corners_W[3], {-2.0, 1.0, 1.0});
  }
}

TEST(FrustumCorners, IdentityPoseFarPlaneIsScaledNearPlane) {
  const auto cam = makeSimpleCamera();
  const auto corners_W = frustumCornersWorld(cam);
  const double scale = cam.farDist / cam.nearDist;

  for (int i = 0; i < 4; ++i) {
    SCOPED_TRACE("corner pair " + std::to_string(i));
    expectVecNear(corners_W[i + 4], scale * corners_W[i]);
  }
}

// 1 m above the origin looking down: X_C = +X_W, Y_C = -Y_W, Z_C = -Z_W.
TEST(FrustumCorners, LookingDownFromAbove) {
  auto cam = makeSimpleCamera();
  cam.nearDist = 0.5;  // near plane: half-height 0.5, half-width 1.0
  cam.T_W_C = Eigen::Translation3d(0.0, 0.0, 1.0) *
              Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX());

  const auto corners_W = frustumCornersWorld(cam);

  // Near top-left in C is (-1.0, -0.5, 0.5).
  SCOPED_TRACE("near top-left");
  expectVecNear(corners_W[0], {-1.0, 0.5, 0.5});
}

TEST(FrustumCorners, PlaneCentresLieOnViewingAxis) {
  auto cam = makeSimpleCamera();
  cam.T_W_C = Eigen::Translation3d(0.3, -1.2, 0.8) *
              Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -0.5).normalized());

  const auto corners_W = frustumCornersWorld(cam);

  const Eigen::Vector3d eye_W = cam.T_W_C.translation();
  const Eigen::Vector3d zC_W = cam.T_W_C.linear().col(2);

  Eigen::Vector3d nearCentre_W = Eigen::Vector3d::Zero();
  Eigen::Vector3d farCentre_W = Eigen::Vector3d::Zero();
  for (int i = 0; i < 4; ++i) {
    nearCentre_W += corners_W[i] / 4.0;
    farCentre_W += corners_W[i + 4] / 4.0;
  }

  {
    SCOPED_TRACE("near centre");
    expectVecNear(nearCentre_W, eye_W + cam.nearDist * zC_W);
  }
  {
    SCOPED_TRACE("far centre");
    expectVecNear(farCentre_W, eye_W + cam.farDist * zC_W);
  }
}

namespace {

ObserverCamera makeTiltedCamera() {
  auto cam = makeSimpleCamera();
  cam.T_W_C = Eigen::Translation3d(0.3, -1.2, 0.8) *
              Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -0.5).normalized());
  return cam;
}

}  // namespace

TEST(InFrustum, AlongTheViewingAxisOnlyBetweenNearAndFar) {
  const auto cam = makeTiltedCamera();
  const Eigen::Vector3d eye_W = cam.T_W_C.translation();
  const Eigen::Vector3d zC_W = cam.T_W_C.linear().col(2);

  EXPECT_TRUE(isInFrustum(cam, eye_W + 2.0 * zC_W));
  EXPECT_FALSE(isInFrustum(cam, eye_W + 0.5 * zC_W));  // before the near plane
  EXPECT_FALSE(isInFrustum(cam, eye_W + 3.5 * zC_W));  // past the far plane
  EXPECT_FALSE(isInFrustum(cam, eye_W - 2.0 * zC_W));  // behind the camera
}

// With W = C the depth is computed exactly, so points on the planes stay on them.
TEST(InFrustum, NearAndFarPlanesCount) {
  const auto cam = makeSimpleCamera();
  EXPECT_TRUE(isInFrustum(cam, {0.0, 0.0, cam.nearDist}));
  EXPECT_TRUE(isInFrustum(cam, {0.0, 0.0, cam.farDist}));
}

// Rim points are the far-plane corners and edge midpoints. 5 % of the way to
// the eye the cross-section shrinks to 0.95, so inner + 0.95 * (rim - centre)
// lies on a side; 0.99 and 1.01 of that land just inside and just outside.
// Aspect 2 makes width and height differ, so swapping them fails here.
TEST(InFrustum, JustInsideAndOutsideTheSides) {
  const auto cam = makeTiltedCamera();
  const auto corners_W = frustumCornersWorld(cam);
  const Eigen::Vector3d centre_W = (corners_W[4] + corners_W[5] + corners_W[6] + corners_W[7]) / 4.0;
  const Eigen::Vector3d inner_W = centre_W + 0.05 * (cam.T_W_C.translation() - centre_W);

  std::vector<Eigen::Vector3d> rim_W(corners_W.begin() + 4, corners_W.end());
  for (int i = 0; i < 4; ++i) {
    rim_W.push_back((corners_W[4 + i] + corners_W[4 + (i + 1) % 4]) / 2.0);
  }
  for (std::size_t k = 0; k < rim_W.size(); ++k) {
    const Eigen::Vector3d toSide_W = 0.95 * (rim_W[k] - centre_W);
    EXPECT_TRUE(isInFrustum(cam, inner_W + 0.99 * toSide_W)) << "rim point " << k;
    EXPECT_FALSE(isInFrustum(cam, inner_W + 1.01 * toSide_W)) << "rim point " << k;
  }
}
