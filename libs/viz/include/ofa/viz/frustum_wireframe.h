#pragma once

#include <array>

#include <Eigen/Core>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace ofa::viz {

// Line drawing of a viewing frustum, ready for a vtkPolyDataMapper.
//
// Input: the camera origin (apex) and the 8 corners in the order returned by
// perception::frustumCornersWorld (near TL TR BR BL, then far TL TR BR BL).
//
// Output: 9 points (0 = apex, 1..8 = corners[0..7]) and 16 line cells:
//   4 near-plane edges, 4 far-plane edges, 4 near-to-far edges,
//   4 apex-to-near edges.
vtkSmartPointer<vtkPolyData> makeFrustumWireframe(
    const Eigen::Vector3d& apex,
    const std::array<Eigen::Vector3d, 8>& corners);

}  // namespace ofa::viz
