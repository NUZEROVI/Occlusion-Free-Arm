#include "ofa/viz/frustum_wireframe.h"

#include <vtkCellArray.h>
#include <vtkPoints.h>

namespace ofa::viz {

vtkSmartPointer<vtkPolyData> makeFrustumWireframe(
    const Eigen::Vector3d& apex,
    const std::array<Eigen::Vector3d, 8>& corners) {
  auto points = vtkSmartPointer<vtkPoints>::New();
  points->InsertNextPoint(apex.x(), apex.y(), apex.z());  // id 0
  for (const auto& c : corners) {                          // ids 1..8
    points->InsertNextPoint(c.x(), c.y(), c.z());
  }

  auto lines = vtkSmartPointer<vtkCellArray>::New();
  constexpr vtkIdType kApex = 0;
  for (vtkIdType i = 0; i < 4; ++i) {
    const vtkIdType nearA = 1 + i;
    const vtkIdType nearB = 1 + (i + 1) % 4;
    const vtkIdType farA = 5 + i;
    const vtkIdType farB = 5 + (i + 1) % 4;
    lines->InsertNextCell({nearA, nearB});  // near-plane edge
    lines->InsertNextCell({farA, farB});    // far-plane edge
    lines->InsertNextCell({nearA, farA});   // near-to-far edge
    lines->InsertNextCell({kApex, nearA});  // apex-to-near edge
  }

  auto polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(points);
  polyData->SetLines(lines);
  return polyData;
}

}  // namespace ofa::viz
