#include "ofa/geometry/pose.h"

#include <cassert>

namespace ofa::geometry {

Pose lookAt(const Eigen::Vector3d& eye,
            const Eigen::Vector3d& target,
            const Eigen::Vector3d& up) {
  const Eigen::Vector3d zAxis = (target - eye).normalized();

  const Eigen::Vector3d right = zAxis.cross(up);
  assert(right.norm() > 1e-9 && "lookAt: view direction is parallel to up");
  const Eigen::Vector3d xAxis = right.normalized();

  const Eigen::Vector3d yAxis = zAxis.cross(xAxis);  // already unit length

  Pose T_W_C = Pose::Identity();
  T_W_C.linear().col(0) = xAxis;
  T_W_C.linear().col(1) = yAxis;
  T_W_C.linear().col(2) = zAxis;
  T_W_C.translation() = eye;
  return T_W_C;
}

}  // namespace ofa::geometry
