#pragma once

#include <optional>
#include <string>

#include "ofa/geometry/triangle_mesh.h"

namespace ofa::viz {

// Reads a PLY file (ASCII or binary) with vtkPLYReader. Vertices come in file
// order, including any that no face uses, and faces keep their vertex order.
// Returns nothing if the file cannot be read, has no faces, or has a face that
// is not a triangle.
std::optional<geometry::TriangleMesh> readPlyMesh(const std::string& path);

}  // namespace ofa::viz
