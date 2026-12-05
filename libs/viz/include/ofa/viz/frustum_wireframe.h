#pragma once

#include <array>

#include <Eigen/Core>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace ofa::viz {

// Point 0 is the apex; points 1..8 are the corners in
// perception::frustumCornersWorld order. 16 line cells: near and far
// rectangles, near-to-far edges, apex-to-near edges.
vtkSmartPointer<vtkPolyData> makeFrustumWireframe(
    const Eigen::Vector3d& apex,
    const std::array<Eigen::Vector3d, 8>& corners);

}  // namespace ofa::viz
