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

const Eigen::Vector3d kEye(0.9, -0.55, 1.05);
const Eigen::Vector3d kTarget(-0.15, 0.45, 0.15);

}  // namespace

// Looking along +X_W from 1 m height: X_C = -Y_W, Y_C = -Z_W, Z_C = +X_W.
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

TEST(LookAt, RotationIsOrthonormalAndRightHanded) {
  const Eigen::Matrix3d R = lookAt(kEye, kTarget).linear();

  EXPECT_TRUE((R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), kTol));
  EXPECT_NEAR(R.determinant(), 1.0, kTol);
}

TEST(LookAt, TargetLiesOnOpticalAxis) {
  const Pose T_W_C = lookAt(kEye, kTarget);
  const Eigen::Vector3d target_C = T_W_C.inverse() * kTarget;

  expectVecNear(target_C, {0.0, 0.0, (kTarget - kEye).norm()});
}

TEST(LookAt, NoRollAndImageDownPointsDown) {
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d R = lookAt(kEye, kTarget, up).linear();

  EXPECT_NEAR(R.col(0).dot(up), 0.0, kTol);
  EXPECT_LT(R.col(1).dot(up), 0.0);
}
