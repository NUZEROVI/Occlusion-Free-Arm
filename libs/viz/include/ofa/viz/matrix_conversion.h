#pragma once

#include <vtkMatrix4x4.h>
#include <vtkSmartPointer.h>

#include "ofa/geometry/pose.h"

namespace ofa::viz {

// The only place in the project where 4x4 matrices cross between Eigen and VTK.
//
// Both libraries mean the same thing mathematically (matrix * column vector),
// but store the 16 numbers in opposite orders:
//   Eigen          column-major: m(0,0) m(1,0) m(2,0) m(3,0) m(0,1) ...
//   vtkMatrix4x4   row-major:    m(0,0) m(0,1) m(0,2) m(0,3) m(1,0) ...
// So the conversion copies element by element, vtk(i, j) = T(i, j),
// and never copies raw memory.

vtkSmartPointer<vtkMatrix4x4> toVtkMatrix(const geometry::Pose& T);

// Precondition: m is a rigid transform (rotation + translation, last row 0 0 0 1).
geometry::Pose fromVtkMatrix(const vtkMatrix4x4& m);

}  // namespace ofa::viz
