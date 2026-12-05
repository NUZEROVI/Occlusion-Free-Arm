#include <cstdint>
#include <vector>

#include <gtest/gtest.h>
#include <vtkCellArray.h>
#include <vtkCellData.h>
#include <vtkCellType.h>
#include <vtkDataArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>

#include "ofa/viz/sight_lines.h"

using ofa::viz::makeSightLines;

namespace {

const Eigen::Vector3d kEye(0.95, -0.55, 1.05);
const std::vector<Eigen::Vector3d> kEnds{{-0.1, 0.4, 0.2}, {-0.2, 0.5, 0.1}, {-0.15, 0.3, 0.25}};
const std::vector<std::uint8_t> kClear{1, 1, 0};  // not a palindrome, so order shows

}  // namespace

TEST(SightLines, PointsAreTheEyeThenTheEnds) {
  const auto pd = makeSightLines(kEye, kEnds, kClear);

  ASSERT_EQ(pd->GetNumberOfPoints(), 4);
  double p[3];
  pd->GetPoint(0, p);
  EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), kEye);
  for (vtkIdType k = 0; k < 3; ++k) {
    pd->GetPoint(k + 1, p);
    EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), kEnds[k]) << "end " << k;
  }
}

TEST(SightLines, OneVertexAndOneLinePerEnd) {
  const auto pd = makeSightLines(kEye, kEnds, kClear);

  ASSERT_EQ(pd->GetNumberOfVerts(), 3);
  ASSERT_EQ(pd->GetNumberOfLines(), 3);
  vtkNew<vtkIdList> ids;
  for (vtkIdType k = 0; k < 3; ++k) {
    pd->GetVerts()->GetCellAtId(k, ids);
    ASSERT_EQ(ids->GetNumberOfIds(), 1);
    EXPECT_EQ(ids->GetId(0), k + 1) << "vertex " << k;

    pd->GetLines()->GetCellAtId(k, ids);
    ASSERT_EQ(ids->GetNumberOfIds(), 2);
    EXPECT_EQ(ids->GetId(0), 0) << "line " << k;
    EXPECT_EQ(ids->GetId(1), k + 1) << "line " << k;
  }
}

// Asks VTK itself which cell ids are vertices and which are lines, so the
// scalars are checked against the numbering VTK actually uses.
TEST(SightLines, ClearFlagsFollowVtkCellNumbering) {
  const auto pd = makeSightLines(kEye, kEnds, kClear);

  vtkDataArray* flags = pd->GetCellData()->GetScalars();
  ASSERT_NE(flags, nullptr);
  EXPECT_STREQ(flags->GetName(), "clear");
  ASSERT_EQ(flags->GetNumberOfTuples(), 6);

  vtkNew<vtkIdList> ids;
  for (vtkIdType cell = 0; cell < 6; ++cell) {
    pd->GetCellPoints(cell, ids);
    const vtkIdType end = ids->GetId(ids->GetNumberOfIds() - 1) - 1;
    EXPECT_EQ(pd->GetCellType(cell), cell < 3 ? VTK_VERTEX : VTK_LINE) << "cell " << cell;
    EXPECT_EQ(flags->GetTuple1(cell), kClear[end]) << "cell " << cell;
  }
}

TEST(SightLines, NoEndsGivesOnlyTheEye) {
  const auto pd = makeSightLines(kEye, {}, {});

  EXPECT_EQ(pd->GetNumberOfPoints(), 1);
  EXPECT_EQ(pd->GetNumberOfCells(), 0);
}
