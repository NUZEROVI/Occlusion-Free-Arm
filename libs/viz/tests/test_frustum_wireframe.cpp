#include <algorithm>
#include <set>
#include <utility>

#include <gtest/gtest.h>
#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>

#include "ofa/viz/frustum_wireframe.h"

using ofa::viz::makeFrustumWireframe;

namespace {

std::array<Eigen::Vector3d, 8> makeCorners() {
  std::array<Eigen::Vector3d, 8> c;
  for (int i = 0; i < 8; ++i) {
    c[i] = Eigen::Vector3d(i, 10.0 * i, 100.0 * i);  // distinct, easy to recognise
  }
  return c;
}

// All line cells as unordered pairs {a, b} with a < b.
std::set<std::pair<vtkIdType, vtkIdType>> edgeSet(vtkPolyData* pd) {
  std::set<std::pair<vtkIdType, vtkIdType>> edges;
  vtkNew<vtkIdList> ids;
  auto* lines = pd->GetLines();
  for (vtkIdType cell = 0; cell < lines->GetNumberOfCells(); ++cell) {
    lines->GetCellAtId(cell, ids);
    const vtkIdType a = ids->GetId(0);
    const vtkIdType b = ids->GetId(1);
    edges.insert({std::min(a, b), std::max(a, b)});
  }
  return edges;
}

}  // namespace

TEST(FrustumWireframe, PointsAreApexThenCornersInOrder) {
  const Eigen::Vector3d apex(-1.0, -2.0, -3.0);
  const auto corners = makeCorners();
  const auto pd = makeFrustumWireframe(apex, corners);

  ASSERT_EQ(pd->GetNumberOfPoints(), 9);
  double p[3];
  pd->GetPoint(0, p);
  EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), apex);
  for (int i = 0; i < 8; ++i) {
    pd->GetPoint(1 + i, p);
    EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), corners[i]) << "corner " << i;
  }
}

TEST(FrustumWireframe, HasTheSixteenExpectedEdges) {
  const auto pd = makeFrustumWireframe(Eigen::Vector3d::Zero(), makeCorners());

  ASSERT_EQ(pd->GetNumberOfLines(), 16);
  const auto edges = edgeSet(pd);
  EXPECT_EQ(edges.size(), 16u);  // no duplicates

  // Point ids: 0 apex, 1-4 near TL TR BR BL, 5-8 far TL TR BR BL.
  const std::set<std::pair<vtkIdType, vtkIdType>> expected = {
      {1, 2}, {2, 3}, {3, 4}, {1, 4},  // near rectangle
      {5, 6}, {6, 7}, {7, 8}, {5, 8},  // far rectangle
      {1, 5}, {2, 6}, {3, 7}, {4, 8},  // near to far
      {0, 1}, {0, 2}, {0, 3}, {0, 4},  // apex to near
  };
  EXPECT_EQ(edges, expected);
}
