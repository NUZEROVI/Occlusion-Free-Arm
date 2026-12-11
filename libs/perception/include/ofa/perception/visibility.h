#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "ofa/geometry/triangle_mesh.h"
#include "ofa/perception/observer_camera.h"
#include "ofa/perception/surface_samples.h"

namespace ofa::perception {

// The samples the camera would see if nothing else were in the scene: inside
// the frustum, facing the camera, and not hidden behind another part of the
// target. They are the denominator of the visible ratio, so they only need
// recomputing when the camera or the target moves. Assumes the target is a
// solid whose triangles face outward, so a sample facing away is hidden.
// Positions are in W, in metres.
std::vector<Eigen::Vector3d> selectReferencePoints(const ObserverCamera& cam,
                                                   const geometry::TriangleMesh& target,
                                                   const std::vector<SurfaceSample>& samples);

struct Visibility {
  std::vector<std::uint8_t> clear;  // per reference point: 1 if nothing is in the way
  int clearCount = 0;

  // Share of the reference points that are clear; 0 when there are none.
  double ratio() const;
};

// A reference point is blocked if a triangle of any occluder crosses the
// segment from the eye to it, both ends excluded. The target is not passed as
// an occluder: selectReferencePoints() has already removed what it hides.
Visibility measureVisibility(const ObserverCamera& cam,
                             const std::vector<Eigen::Vector3d>& referencePoints_W,
                             const std::vector<const geometry::TriangleMesh*>& occluders);

}  // namespace ofa::perception
