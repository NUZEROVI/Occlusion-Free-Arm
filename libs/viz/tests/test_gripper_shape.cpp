#include <cmath>

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>

#include "ofa/viz/gripper_shape.h"

using ofa::viz::GripperShape;
using ofa::viz::makeGripper;

namespace {

constexpr double kTol = 1e-12;
constexpr double kOpen = 0.04;
constexpr double kClosed = 0.004;

Eigen::Vector3d point(vtkPolyData* pd, vtkIdType i) {
  double p[3];
  pd->GetPoint(i, p);
  return {p[0], p[1], p[2]};
}

// Positive when every face points outward (divergence theorem, quads split
// into two triangles).
double signedVolume(vtkPolyData* pd) {
  double sum = 0.0;
  vtkNew<vtkIdList> ids;
  for (vtkIdType c = 0; c < pd->GetNumberOfPolys(); ++c) {
    pd->GetPolys()->GetCellAtId(c, ids);
    const Eigen::Vector3d a = point(pd, ids->GetId(0));
    for (vtkIdType k = 1; k + 1 < ids->GetNumberOfIds(); ++k) {
      sum += a.dot(point(pd, ids->GetId(k)).cross(point(pd, ids->GetId(k + 1))));
    }
  }
  return sum / 6.0;
}

}  // namespace

TEST(GripperShape, ThreeBoxesOfSixQuads) {
  const auto pd = makeGripper(GripperShape{}, kOpen);

  EXPECT_EQ(pd->GetNumberOfPoints(), 24);
  ASSERT_EQ(pd->GetNumberOfPolys(), 18);
  vtkNew<vtkIdList> ids;
  for (vtkIdType c = 0; c < 18; ++c) {
    pd->GetPolys()->GetCellAtId(c, ids);
    EXPECT_EQ(ids->GetNumberOfIds(), 4) << "cell " << c;
  }
}

TEST(GripperShape, TipsAtTheTcpAndPalmOnTop) {
  const GripperShape shape;
  const auto pd = makeGripper(shape, kOpen);

  double b[6];
  pd->GetBounds(b);
  EXPECT_NEAR(b[0], -0.03, kTol);  // finger outer faces line up with the palm ends
  EXPECT_NEAR(b[1], 0.03, kTol);
  EXPECT_NEAR(b[2], -0.01, kTol);
  EXPECT_NEAR(b[3], 0.01, kTol);
  EXPECT_NEAR(b[4], -0.075, kTol);
  EXPECT_NEAR(b[5], 0.0, kTol);

  for (vtkIdType i = 0; i < 8; ++i) {  // palm
    EXPECT_LE(point(pd, i).z(), -shape.fingerLength + kTol) << "point " << i;
  }
}

TEST(GripperShape, FingersOpenAndCloseAlongX) {
  for (double gap : {kOpen, kClosed}) {
    const auto pd = makeGripper(GripperShape{}, gap);

    double innerMinus = -1.0;
    double innerPlus = 1.0;
    for (vtkIdType i = 8; i < 16; ++i) {
      innerMinus = std::max(innerMinus, point(pd, i).x());
    }
    for (vtkIdType i = 16; i < 24; ++i) {
      innerPlus = std::min(innerPlus, point(pd, i).x());
    }
    EXPECT_NEAR(innerMinus, -0.5 * gap, kTol) << "gap " << gap;
    EXPECT_NEAR(innerPlus, 0.5 * gap, kTol) << "gap " << gap;
  }
}

TEST(GripperShape, FacesPointOutward) {
  const GripperShape s;
  const auto pd = makeGripper(s, kOpen);

  const double palm = s.palmLength * s.fingerWidth * s.palmThickness;
  const double finger = s.fingerThickness * s.fingerWidth * s.fingerLength;
  EXPECT_NEAR(signedVolume(pd), palm + 2.0 * finger, kTol);
}
