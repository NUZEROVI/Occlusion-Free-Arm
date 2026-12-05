#include "ofa/viz/mesh_io.h"

#include <vtkNew.h>
#include <vtkPLYReader.h>

#include "ofa/viz/mesh_conversion.h"

namespace ofa::viz {

std::optional<geometry::TriangleMesh> readPlyMesh(const std::string& path) {
  // The reader would also give no faces here, but it prints a warning and a
  // pipeline error first.
  if (!vtkPLYReader::CanReadFile(path.c_str())) {
    return std::nullopt;
  }
  vtkNew<vtkPLYReader> reader;
  reader->SetFileName(path.c_str());
  reader->Update();
  vtkPolyData* polyData = reader->GetOutput();
  if (polyData->GetNumberOfPolys() == 0) {
    return std::nullopt;
  }
  return fromPolyData(polyData);
}

}  // namespace ofa::viz
