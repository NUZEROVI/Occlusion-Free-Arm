#include "ofa/perception/visibility.h"

#include "ofa/geometry/ray_triangle.h"

namespace ofa::perception {

namespace {

// Lifts a sample off its own triangle along the normal, so that the segment
// to it ends just before that triangle instead of on it (t = 1 exactly).
constexpr double kSurfaceOffset = 1e-6;  // metres

// True if some triangle crosses the segment strictly between `from` and `to`.
bool segmentHitsMesh(const Eigen::Vector3d& from, const Eigen::Vector3d& to,
                     const geometry::TriangleMesh& mesh) {
  const Eigen::Vector3d direction = to - from;
  for (const auto& t : mesh.triangles) {
    const auto hit = geometry::intersectRayTriangle(from, direction, mesh.vertices[t[0]],
                                                    mesh.vertices[t[1]], mesh.vertices[t[2]]);
    if (hit && *hit < 1.0) {
      return true;
    }
  }
  return false;
}

}  // namespace

std::vector<Eigen::Vector3d> selectReferencePoints(const ObserverCamera& cam,
                                                   const geometry::TriangleMesh& target,
                                                   const std::vector<SurfaceSample>& samples) {
  const Eigen::Vector3d eye = cam.T_W_C.translation();
  std::vector<Eigen::Vector3d> points;
  for (const SurfaceSample& s : samples) {
    if (!isInFrustum(cam, s.point)) {
      continue;
    }
    if (s.normal.dot(eye - s.point) <= 0.0) {
      continue;  // faces away, so the solid itself hides it; also skips the ray test
    }
    if (segmentHitsMesh(eye, s.point + kSurfaceOffset * s.normal, target)) {
      continue;  // behind another part of the target
    }
    points.push_back(s.point);
  }
  return points;
}

double Visibility::ratio() const {
  return clear.empty() ? 0.0 : static_cast<double>(clearCount) / static_cast<double>(clear.size());
}

Visibility measureVisibility(const ObserverCamera& cam,
                             const std::vector<Eigen::Vector3d>& referencePoints,
                             const std::vector<const geometry::TriangleMesh*>& occluders) {
  const Eigen::Vector3d eye = cam.T_W_C.translation();
  Visibility result;
  result.clear.reserve(referencePoints.size());
  for (const Eigen::Vector3d& p : referencePoints) {
    bool blocked = false;
    for (const geometry::TriangleMesh* occluder : occluders) {
      if (segmentHitsMesh(eye, p, *occluder)) {
        blocked = true;
        break;
      }
    }
    result.clear.push_back(blocked ? 0 : 1);
    result.clearCount += blocked ? 0 : 1;
  }
  return result;
}

}  // namespace ofa::perception
