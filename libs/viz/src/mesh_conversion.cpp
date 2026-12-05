#include "ofa/viz/mesh_conversion.h"

#include <cassert>

#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>
#include <vtkPoints.h>

namespace ofa::viz {

vtkSmartPointer<vtkPolyData> toPolyData(const geometry::TriangleMesh& mesh) {
  const auto numVertices = static_cast<vtkIdType>(mesh.vertices.size());
  const auto numTriangles = static_cast<vtkIdType>(mesh.triangles.size());

  auto points = vtkSmartPointer<vtkPoints>::New();
  points->SetDataTypeToDouble();
  points->SetNumberOfPoints(numVertices);
  for (vtkIdType i = 0; i < numVertices; ++i) {
    const Eigen::Vector3d& v = mesh.vertices[i];
    points->SetPoint(i, v.x(), v.y(), v.z());
  }

  auto polys = vtkSmartPointer<vtkCellArray>::New();
  polys->AllocateExact(numTriangles, 3 * numTriangles);
  for (const auto& t : mesh.triangles) {
    polys->InsertNextCell({t[0], t[1], t[2]});
  }

  auto polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(points);
  polyData->SetPolys(polys);
  return polyData;
}

std::optional<geometry::TriangleMesh> fromPolyData(vtkPolyData* polyData) {
  geometry::TriangleMesh mesh;
  mesh.vertices.resize(polyData->GetNumberOfPoints());
  for (vtkIdType i = 0; i < polyData->GetNumberOfPoints(); ++i) {
    polyData->GetPoint(i, mesh.vertices[i].data());
  }

  vtkCellArray* polys = polyData->GetPolys();
  mesh.triangles.reserve(polys->GetNumberOfCells());
  vtkNew<vtkIdList> ids;
  for (vtkIdType cell = 0; cell < polys->GetNumberOfCells(); ++cell) {
    polys->GetCellAtId(cell, ids);
    if (ids->GetNumberOfIds() != 3) {
      return std::nullopt;
    }
    mesh.triangles.push_back({static_cast<int>(ids->GetId(0)), static_cast<int>(ids->GetId(1)),
                              static_cast<int>(ids->GetId(2))});
  }
  return mesh;
}

void updatePoints(vtkPolyData* polyData, const geometry::TriangleMesh& mesh) {
  vtkPoints* points = polyData->GetPoints();
  assert(points->GetNumberOfPoints() == static_cast<vtkIdType>(mesh.vertices.size()));
  for (vtkIdType i = 0; i < points->GetNumberOfPoints(); ++i) {
    points->SetPoint(i, mesh.vertices[i].data());
  }
  points->Modified();  // SetPoint does not do this itself
}

}  // namespace ofa::viz
