#include <gtest/gtest.h>
#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>
#include <vtkPoints.h>

#include "ofa/viz/mesh_conversion.h"

using ofa::geometry::TriangleMesh;
using ofa::viz::toPolyData;

namespace {

// Two triangles sharing edge 1-2, listed in a non-sorted order so that a
// reordering or a flipped winding is visible.
TriangleMesh makeTwoTriangles() {
  TriangleMesh mesh;
  mesh.vertices = {
      {0.1, 0.2, 0.3},
      {1.25, -0.5, 0.75},
      {0.4, 1.6, -0.2},
      {1.9, 1.1, 0.05},
  };
  mesh.triangles = {{2, 0, 1}, {1, 3, 2}};
  return mesh;
}

}  // namespace

TEST(MeshConversion, PointsKeepVertexOrderAndPrecision) {
  const TriangleMesh mesh = makeTwoTriangles();
  const auto pd = toPolyData(mesh);

  ASSERT_EQ(pd->GetNumberOfPoints(), 4);
  EXPECT_EQ(pd->GetPoints()->GetDataType(), VTK_DOUBLE);
  double p[3];
  for (vtkIdType i = 0; i < 4; ++i) {
    pd->GetPoint(i, p);
    EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), mesh.vertices[i]) << "vertex " << i;
  }
}

TEST(MeshConversion, TrianglesKeepIndicesInOrder) {
  const TriangleMesh mesh = makeTwoTriangles();
  const auto pd = toPolyData(mesh);

  ASSERT_EQ(pd->GetNumberOfPolys(), 2);
  vtkNew<vtkIdList> ids;
  for (vtkIdType cell = 0; cell < 2; ++cell) {
    pd->GetPolys()->GetCellAtId(cell, ids);
    ASSERT_EQ(ids->GetNumberOfIds(), 3);
    for (vtkIdType k = 0; k < 3; ++k) {
      EXPECT_EQ(ids->GetId(k), mesh.triangles[cell][k]) << "triangle " << cell << ", corner " << k;
    }
  }
}

TEST(MeshConversion, EmptyMeshGivesEmptyPolyData) {
  const auto pd = toPolyData(TriangleMesh{});

  EXPECT_EQ(pd->GetNumberOfPoints(), 0);
  EXPECT_EQ(pd->GetNumberOfPolys(), 0);
}
