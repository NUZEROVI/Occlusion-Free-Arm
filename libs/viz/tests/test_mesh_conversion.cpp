#include <gtest/gtest.h>
#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>
#include <vtkPoints.h>

#include "ofa/viz/mesh_conversion.h"

using ofa::geometry::TriangleMesh;
using ofa::viz::fromPolyData;
using ofa::viz::toPolyData;
using ofa::viz::updatePoints;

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

TEST(MeshConversion, FromPolyDataUndoesToPolyData) {
  const TriangleMesh mesh = makeTwoTriangles();
  const auto back = fromPolyData(toPolyData(mesh));

  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->vertices, mesh.vertices);
  EXPECT_EQ(back->triangles, mesh.triangles);
}

TEST(MeshConversion, FromPolyDataIgnoresVerticesAndLines) {
  auto pd = toPolyData(makeTwoTriangles());
  vtkNew<vtkCellArray> verts;
  verts->InsertNextCell({3});
  vtkNew<vtkCellArray> lines;
  lines->InsertNextCell({0, 3});
  pd->SetVerts(verts);
  pd->SetLines(lines);

  const auto back = fromPolyData(pd);

  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->triangles, makeTwoTriangles().triangles);
}

TEST(MeshConversion, FromPolyDataRejectsAQuad) {
  auto pd = toPolyData(makeTwoTriangles());
  pd->GetPolys()->InsertNextCell({0, 1, 3, 2});

  EXPECT_FALSE(fromPolyData(pd).has_value());
}

TEST(MeshConversion, UpdatePointsCopiesVerticesAndMarksThemModified) {
  TriangleMesh mesh = makeTwoTriangles();
  const auto pd = toPolyData(mesh);
  const vtkMTimeType before = pd->GetPoints()->GetMTime();

  for (auto& v : mesh.vertices) {
    v += Eigen::Vector3d(0.5, -0.25, 1.0);
  }
  updatePoints(pd, mesh);

  EXPECT_GT(pd->GetPoints()->GetMTime(), before);
  double p[3];
  for (vtkIdType i = 0; i < 4; ++i) {
    pd->GetPoint(i, p);
    EXPECT_EQ(Eigen::Vector3d(p[0], p[1], p[2]), mesh.vertices[i]) << "vertex " << i;
  }
  EXPECT_EQ(pd->GetNumberOfPolys(), 2);
}
