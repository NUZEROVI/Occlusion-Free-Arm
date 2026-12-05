#include "ofa/viz/matrix_conversion.h"

namespace ofa::viz {

vtkSmartPointer<vtkMatrix4x4> toVtkMatrix(const geometry::Pose& T) {
  auto m = vtkSmartPointer<vtkMatrix4x4>::New();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      m->SetElement(i, j, T.matrix()(i, j));
    }
  }
  return m;
}

geometry::Pose fromVtkMatrix(const vtkMatrix4x4& m) {
  geometry::Pose T;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      T.matrix()(i, j) = m.GetElement(i, j);
    }
  }
  return T;
}

}  // namespace ofa::viz
