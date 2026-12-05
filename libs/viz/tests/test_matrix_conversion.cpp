#include <gtest/gtest.h>

#include "ofa/viz/matrix_conversion.h"

using ofa::geometry::Pose;
using ofa::viz::fromVtkMatrix;
using ofa::viz::toVtkMatrix;

namespace {

// Rotation about a tilted axis plus a translation: the matrix is far from
// symmetric, so a transposed copy cannot accidentally look correct.
Pose makeAsymmetricPose() {
  return Pose(Eigen::Translation3d(1.0, 2.0, 3.0) *
              Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -0.5).normalized()));
}

}  // namespace

TEST(MatrixConversion, ToVtkCopiesEveryElementInPlace) {
  const Pose T = makeAsymmetricPose();
  const auto m = toVtkMatrix(T);

  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      EXPECT_EQ(m->GetElement(i, j), T.matrix()(i, j)) << "at (" << i << ", " << j << ")";
    }
  }
  // Translation lives in the last COLUMN, not the last row.
  EXPECT_EQ(m->GetElement(0, 3), 1.0);
  EXPECT_EQ(m->GetElement(1, 3), 2.0);
  EXPECT_EQ(m->GetElement(2, 3), 3.0);
}

TEST(MatrixConversion, RoundTripIsExact) {
  const Pose T = makeAsymmetricPose();
  const Pose back = fromVtkMatrix(*toVtkMatrix(T));

  EXPECT_EQ(back.matrix(), T.matrix());
}

// Same matrix, same point: VTK and Eigen must move it to the same place.
TEST(MatrixConversion, BothLibrariesTransformAPointTheSameWay) {
  const Pose T = makeAsymmetricPose();
  const Eigen::Vector3d p(0.3, -1.2, 0.8);

  const Eigen::Vector3d expected = T * p;

  const double in[4] = {p.x(), p.y(), p.z(), 1.0};  // homogeneous point, w = 1
  double out[4];
  toVtkMatrix(T)->MultiplyPoint(in, out);

  EXPECT_NEAR(out[0], expected.x(), 1e-12);
  EXPECT_NEAR(out[1], expected.y(), 1e-12);
  EXPECT_NEAR(out[2], expected.z(), 1e-12);
  EXPECT_NEAR(out[3], 1.0, 1e-12);
}

// Documents the pitfall: handing Eigen's raw memory to VTK, which reads it as
// row-major, produces the TRANSPOSE. This is why the conversion loops over (i, j).
TEST(MatrixConversion, NaiveMemoryCopyGivesTranspose) {
  const Pose T = makeAsymmetricPose();

  auto naive = vtkSmartPointer<vtkMatrix4x4>::New();
  naive->DeepCopy(T.matrix().data());  // WRONG on purpose

  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      EXPECT_EQ(naive->GetElement(i, j), T.matrix()(j, i)) << "at (" << i << ", " << j << ")";
    }
  }
}
