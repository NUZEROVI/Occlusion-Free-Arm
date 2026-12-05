#pragma once

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::viz {

// One double-precision point per vertex, in the same order, and one triangle
// cell per triangle with its vertex order (and so its winding) unchanged.
vtkSmartPointer<vtkPolyData> toPolyData(const geometry::TriangleMesh& mesh);

}  // namespace ofa::viz
