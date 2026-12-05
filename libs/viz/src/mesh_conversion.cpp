#include "ofa/viz/mesh_conversion.h"

#include <vtkCellArray.h>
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

}  // namespace ofa::viz
