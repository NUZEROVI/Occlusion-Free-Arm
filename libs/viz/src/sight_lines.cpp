#include "ofa/viz/sight_lines.h"

#include <cassert>

#include <vtkCellArray.h>
#include <vtkCellData.h>
#include <vtkPoints.h>
#include <vtkUnsignedCharArray.h>

namespace ofa::viz {

vtkSmartPointer<vtkPolyData> makeSightLines(const Eigen::Vector3d& eye,
                                            const std::vector<Eigen::Vector3d>& ends,
                                            const std::vector<std::uint8_t>& clear) {
  assert(ends.size() == clear.size());
  const auto n = static_cast<vtkIdType>(ends.size());

  auto points = vtkSmartPointer<vtkPoints>::New();
  points->SetDataTypeToDouble();
  points->SetNumberOfPoints(n + 1);
  points->SetPoint(0, eye.data());
  for (vtkIdType k = 0; k < n; ++k) {
    points->SetPoint(k + 1, ends[k].data());
  }

  auto verts = vtkSmartPointer<vtkCellArray>::New();
  auto lines = vtkSmartPointer<vtkCellArray>::New();
  verts->AllocateExact(n, n);
  lines->AllocateExact(n, 2 * n);
  for (vtkIdType k = 0; k < n; ++k) {
    verts->InsertNextCell({k + 1});
    lines->InsertNextCell({0, k + 1});
  }

  // vtkPolyData numbers its cells vertices first, then lines.
  auto flags = vtkSmartPointer<vtkUnsignedCharArray>::New();
  flags->SetName("clear");
  flags->SetNumberOfValues(2 * n);
  for (vtkIdType k = 0; k < n; ++k) {
    flags->SetValue(k, clear[k]);
    flags->SetValue(n + k, clear[k]);
  }

  auto polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(points);
  polyData->SetVerts(verts);
  polyData->SetLines(lines);
  polyData->GetCellData()->SetScalars(flags);
  return polyData;
}

}  // namespace ofa::viz
