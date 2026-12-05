#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace ofa::viz {

// Lines of sight from `eye` to each of `ends`. Point 0 is the eye and point
// k + 1 is ends[k]. Cells: one vertex per end, then one line per end from the
// eye. The cell scalars, an unsigned char array named "clear", hold clear[k]
// for both vertex k and line k. Requires ends.size() == clear.size().
vtkSmartPointer<vtkPolyData> makeSightLines(const Eigen::Vector3d& eye,
                                            const std::vector<Eigen::Vector3d>& ends,
                                            const std::vector<std::uint8_t>& clear);

}  // namespace ofa::viz
