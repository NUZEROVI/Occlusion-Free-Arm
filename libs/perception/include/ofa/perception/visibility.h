#pragma once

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
// Scene units are metres.
std::vector<Eigen::Vector3d> selectReferencePoints(const ObserverCamera& cam,
                                                   const geometry::TriangleMesh& target,
                                                   const std::vector<SurfaceSample>& samples);

}  // namespace ofa::perception
