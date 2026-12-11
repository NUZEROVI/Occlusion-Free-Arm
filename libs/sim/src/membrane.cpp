#include "ofa/sim/membrane.h"

#include <algorithm>
#include <cassert>
#include <limits>
#include <utility>

namespace ofa::sim {

Membrane::Membrane(geometry::TriangleMesh rest, const std::vector<int>& pinned)
    : rest_(std::move(rest)), mesh_(rest_), pinned_(pinned), isPinned_(rest_.vertices.size(), 0) {
  for (int i : pinned_) {
    assert(i >= 0 && i < static_cast<int>(isPinned_.size()));
    isPinned_[i] = 1;
  }
}

double Membrane::distanceToNearestFree(const Eigen::Vector3d& p_W) const {
  double d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < mesh_.vertices.size(); ++i) {
    if (!isPinned_[i]) {
      d = std::min(d, (mesh_.vertices[i] - p_W).norm());
    }
  }
  return d;
}

int Membrane::grasp(const geometry::Pose& T_W_G, double radius) {
  assert(!grasped_);
  const int n = static_cast<int>(mesh_.vertices.size());
  const Eigen::Vector3d tcp_W = T_W_G.translation();

  std::vector<int> bound;
  for (int i = 0; i < n; ++i) {
    if (!isPinned_[i] && (mesh_.vertices[i] - tcp_W).norm() <= radius) {
      bound.push_back(i);
    }
  }
  if (bound.empty()) {
    return 0;
  }

  // Distances on the rest sheet, so a vertex's weight does not depend on how
  // the sheet happens to be folded now.
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const auto nearest = [&](int i, const std::vector<int>& to) {
    double d = kInf;
    for (int k : to) {
      d = std::min(d, (rest_.vertices[i] - rest_.vertices[k]).norm());
    }
    return d;
  };
  // Exactly 1 for grasped vertices (0 from `bound`) and exactly 0 for pinned
  // ones (0 from `pinned_`).
  weight_.resize(n);
  for (int i = 0; i < n; ++i) {
    const double toPinned = nearest(i, pinned_);
    weight_[i] = toPinned == kInf ? 1.0 : toPinned / (toPinned + nearest(i, bound));
  }

  atGrasp_W_ = mesh_.vertices;
  T_G_W_atGrasp_ = T_W_G.inverse();
  grasped_ = true;
  return static_cast<int>(bound.size());
}

void Membrane::follow(const geometry::Pose& T_W_G) {
  if (!grasped_) {
    return;
  }
  // Where a point fixed to the gripper at the grasp has been carried to.
  const geometry::Pose carried = T_W_G * T_G_W_atGrasp_;
  for (std::size_t i = 0; i < mesh_.vertices.size(); ++i) {
    const Eigen::Vector3d& p_W = atGrasp_W_[i];
    mesh_.vertices[i] = p_W + weight_[i] * (carried * p_W - p_W);
  }
}

void Membrane::release() {
  grasped_ = false;
  atGrasp_W_.clear();
  weight_.clear();
}

}  // namespace ofa::sim
