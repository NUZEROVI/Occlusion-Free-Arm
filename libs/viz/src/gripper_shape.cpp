#include "ofa/viz/gripper_shape.h"

#include <vtkCellArray.h>
#include <vtkPoints.h>

namespace ofa::viz {

namespace {

// Corner k of the box has x from bit 0, y from bit 1 and z from bit 2
// (0 = lo, 1 = hi). Each face is counter-clockwise seen from outside.
constexpr vtkIdType kFaces[6][4] = {
    {0, 2, 3, 1},  // -Z
    {4, 5, 7, 6},  // +Z
    {0, 1, 5, 4},  // -Y
    {2, 6, 7, 3},  // +Y
    {0, 4, 6, 2},  // -X
    {1, 3, 7, 5},  // +X
};

void addBox(vtkPoints* points, vtkCellArray* quads, const double lo[3], const double hi[3]) {
  const vtkIdType first = points->GetNumberOfPoints();
  for (int k = 0; k < 8; ++k) {
    points->InsertNextPoint((k & 1) ? hi[0] : lo[0], (k & 2) ? hi[1] : lo[1],
                            (k & 4) ? hi[2] : lo[2]);
  }
  for (const auto& face : kFaces) {
    quads->InsertNextCell({first + face[0], first + face[1], first + face[2], first + face[3]});
  }
}

}  // namespace

vtkSmartPointer<vtkPolyData> makeGripper(const GripperShape& shape, double gap) {
  auto points = vtkSmartPointer<vtkPoints>::New();
  points->SetDataTypeToDouble();
  auto quads = vtkSmartPointer<vtkCellArray>::New();

  const double halfWidth = 0.5 * shape.fingerWidth;
  const double fingerTop = -shape.fingerLength;

  const double palmLo[3] = {-0.5 * shape.palmLength, -halfWidth, fingerTop - shape.palmThickness};
  const double palmHi[3] = {0.5 * shape.palmLength, halfWidth, fingerTop};
  addBox(points, quads, palmLo, palmHi);

  const double inner = 0.5 * gap;
  const double outer = inner + shape.fingerThickness;
  const double minusLo[3] = {-outer, -halfWidth, fingerTop};
  const double minusHi[3] = {-inner, halfWidth, 0.0};
  addBox(points, quads, minusLo, minusHi);
  const double plusLo[3] = {inner, -halfWidth, fingerTop};
  const double plusHi[3] = {outer, halfWidth, 0.0};
  addBox(points, quads, plusLo, plusHi);

  auto polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(points);
  polyData->SetPolys(quads);
  return polyData;
}

}  // namespace ofa::viz
