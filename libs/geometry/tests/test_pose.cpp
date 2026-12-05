#include <gtest/gtest.h>

#include "ofa/geometry/pose.h"

using ofa::geometry::lookAt;
using ofa::geometry::Pose;

namespace {

constexpr double kTol = 1e-12;

void expectVecNear(const Eigen::Vector3d& actual,
                   const Eigen::Vector3d& expected,
                   double tol = kTol) {
  EXPECT_NEAR(actual.x(), expected.x(), tol);
  EXPECT_NEAR(actual.y(), expected.y(), tol);
  EXPECT_NEAR(actual.z(), expected.z(), tol);
}

// A general-looking camera placement used by several tests.
const Eigen::Vector3d kEye(0.9, -0.55, 1.05);
const Eigen::Vector3d kTarget(-0.15, 0.45, 0.15);

}  // namespace

// Camera 1 m above the ground looking horizontally along +X_W, up = +Z_W.
// By hand:
//   Z_C = (1, 0, 0)                        looks along +X_W
//   X_C = Z_C x up = (0, -1, 0)            image right = -Y_W
//   Y_C = Z_C x X_C = (0, 0, -1)           image down  = -Z_W
TEST(LookAt, HorizontalViewAlongWorldX) {
  const Pose T_W_C = lookAt({0.0, 0.0, 1.0}, {5.0, 0.0, 1.0});

  {
    SCOPED_TRACE("X_C column");
    expectVecNear(T_W_C.linear().col(0), {0.0, -1.0, 0.0});
  }
  {
    SCOPED_TRACE("Y_C column");
    expectVecNear(T_W_C.linear().col(1), {0.0, 0.0, -1.0});
  }
  {
    SCOPED_TRACE("Z_C column");
    expectVecNear(T_W_C.linear().col(2), {1.0, 0.0, 0.0});
  }
  {
    SCOPED_TRACE("origin");
    expectVecNear(T_W_C.translation(), {0.0, 0.0, 1.0});
  }
}

// The rotation part must be a proper rotation: orthonormal columns
// (R^T R = I) and right-handed (det R = +1, not a mirror).
TEST(LookAt, RotationIsOrthonormalAndRightHanded) {
  const Eigen::Matrix3d R = lookAt(kEye, kTarget).linear();

  EXPECT_TRUE((R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), kTol));
  EXPECT_NEAR(R.determinant(), 1.0, kTol);
}

// Seen from the camera, the target sits straight ahead on the optical axis:
//   p_C = T_C_W * p_W = T_W_C.inverse() * p_W = (0, 0, distance)
TEST(LookAt, TargetLiesOnOpticalAxis) {
  const Pose T_W_C = lookAt(kEye, kTarget);
  const Eigen::Vector3d target_C = T_W_C.inverse() * kTarget;

  expectVecNear(target_C, {0.0, 0.0, (kTarget - kEye).norm()});
}

// No roll: image right is horizontal, and image down points downwards.
TEST(LookAt, NoRollAndImageDownPointsDown) {
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d R = lookAt(kEye, kTarget, up).linear();

  EXPECT_NEAR(R.col(0).dot(up), 0.0, kTol);  // X_C has no vertical component
  EXPECT_LT(R.col(1).dot(up), 0.0);          // Y_C points below the horizon
}
