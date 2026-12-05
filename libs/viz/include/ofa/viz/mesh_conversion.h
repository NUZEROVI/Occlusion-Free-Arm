#pragma once

#include <optional>

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::viz {

// One double-precision point per vertex, in the same order, and one triangle
// cell per triangle with its vertex order (and so its winding) unchanged.
vtkSmartPointer<vtkPolyData> toPolyData(const geometry::TriangleMesh& mesh);

// The reverse of toPolyData: every point becomes a vertex in the same order,
// and every polygon cell a triangle with its vertex order kept. Other cells
// (vertices, lines, strips) are ignored. Returns nothing if a polygon cell is
// not a triangle.
std::optional<geometry::TriangleMesh> fromPolyData(vtkPolyData* polyData);

}  // namespace ofa::viz
