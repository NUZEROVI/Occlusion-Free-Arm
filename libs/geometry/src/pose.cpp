#include "ofa/geometry/pose.h"

#include <cassert>

namespace ofa::geometry {

Pose lookAt(const Eigen::Vector3d& eye_W,
            const Eigen::Vector3d& target_W,
            const Eigen::Vector3d& up_W) {
  const Eigen::Vector3d zC_W = (target_W - eye_W).normalized();

  const Eigen::Vector3d right_W = zC_W.cross(up_W);
  assert(right_W.norm() > 1e-9 && "lookAt: view direction is parallel to up");
  const Eigen::Vector3d xC_W = right_W.normalized();

  const Eigen::Vector3d yC_W = zC_W.cross(xC_W);  // already unit length

  Pose T_W_C = Pose::Identity();
  T_W_C.linear().col(0) = xC_W;
  T_W_C.linear().col(1) = yC_W;
  T_W_C.linear().col(2) = zC_W;
  T_W_C.translation() = eye_W;
  return T_W_C;
}

}  // namespace ofa::geometry
