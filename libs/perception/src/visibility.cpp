#include "ofa/perception/visibility.h"

#include <algorithm>
#include <cstddef>

#include "image_grid.h"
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
  std::vector<const SurfaceSample*> candidates;
  std::vector<Eigen::Vector3d> lifted;
  for (const SurfaceSample& s : samples) {
    if (!isInFrustum(cam, s.point)) {
      continue;
    }
    if (s.normal.dot(eye - s.point) <= 0.0) {
      continue;  // faces away, so the solid itself hides it; also skips the ray test
    }
    candidates.push_back(&s);
    lifted.push_back(s.point + kSurfaceOffset * s.normal);
  }

  // Hidden behind another part of the target: the target occludes itself.
  const Visibility seen = measureVisibility(cam, lifted, {&target});
  std::vector<Eigen::Vector3d> points;
  for (std::size_t k = 0; k < candidates.size(); ++k) {
    if (seen.clear[k] != 0) {
      points.push_back(candidates[k]->point);
    }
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
  const geometry::Pose T_C_W = cam.T_W_C.inverse();
  const ImageGrid grid(T_C_W, referencePoints, occluders);

  Visibility result;
  result.clear.reserve(referencePoints.size());
  for (const Eigen::Vector3d& p : referencePoints) {
    const auto crosses = [&](const TriangleRef& r) {
      const geometry::TriangleMesh& mesh = *occluders[r.mesh];
      const auto& t = mesh.triangles[r.triangle];
      const auto hit = geometry::intersectRayTriangle(eye, p - eye, mesh.vertices[t[0]],
                                                      mesh.vertices[t[1]], mesh.vertices[t[2]]);
      return hit && *hit < 1.0;
    };

    const Eigen::Vector3d p_C = T_C_W * p;
    bool blocked = false;
    if (p_C.z() > 0.0) {
      const ImageGrid::Range cell = grid.cellFor(p_C);
      blocked = std::any_of(cell.begin(), cell.end(), crosses) ||
                std::any_of(grid.unbinned().begin(), grid.unbinned().end(), crosses);
    } else {
      // Behind the eye there is no image position: check every triangle.
      blocked = std::any_of(occluders.begin(), occluders.end(), [&](const auto* m) {
        return segmentHitsMesh(eye, p, *m);
      });
    }
    result.clear.push_back(blocked ? 0 : 1);
    result.clearCount += blocked ? 0 : 1;
  }
  return result;
}

}  // namespace ofa::perception
