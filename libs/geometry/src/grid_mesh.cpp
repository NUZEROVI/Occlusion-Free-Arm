#include "ofa/geometry/grid_mesh.h"

#include <cassert>

namespace ofa::geometry {

TriangleMesh makeGridMesh(const GridSpec& spec) {
  assert(spec.countU >= 2 && spec.countV >= 2);

  const Eigen::Vector3d stepU = spec.sideU / (spec.countU - 1);
  const Eigen::Vector3d stepV = spec.sideV / (spec.countV - 1);

  TriangleMesh mesh;
  mesh.vertices.reserve(spec.countU * spec.countV);
  for (int j = 0; j < spec.countV; ++j) {
    for (int i = 0; i < spec.countU; ++i) {
      mesh.vertices.push_back(spec.origin + i * stepU + j * stepV);
    }
  }

  mesh.triangles.reserve(2 * (spec.countU - 1) * (spec.countV - 1));
  for (int j = 0; j + 1 < spec.countV; ++j) {
    for (int i = 0; i + 1 < spec.countU; ++i) {
      const int a = gridIndex(i, j, spec.countU);
      const int b = gridIndex(i + 1, j, spec.countU);
      const int c = gridIndex(i + 1, j + 1, spec.countU);
      const int d = gridIndex(i, j + 1, spec.countU);
      mesh.triangles.push_back({a, b, c});
      mesh.triangles.push_back({a, c, d});
    }
  }
  return mesh;
}

}  // namespace ofa::geometry
