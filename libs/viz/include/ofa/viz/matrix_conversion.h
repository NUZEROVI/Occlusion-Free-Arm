#pragma once

#include <vtkMatrix4x4.h>
#include <vtkSmartPointer.h>

#include "ofa/geometry/pose.h"

namespace ofa::viz {

// Eigen stores matrices column-major and vtkMatrix4x4 row-major, so these
// copy element by element instead of copying memory.

vtkSmartPointer<vtkMatrix4x4> toVtkMatrix(const geometry::Pose& T);

// Requires m to be a rigid transform (last row 0 0 0 1).
geometry::Pose fromVtkMatrix(const vtkMatrix4x4& m);

}  // namespace ofa::viz
