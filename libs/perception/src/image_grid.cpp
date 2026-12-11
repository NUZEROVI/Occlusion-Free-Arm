#include "image_grid.h"

#include <cmath>
#include <limits>

namespace ofa::perception {

namespace {

constexpr int kSide = 32;  // cells along each image axis
constexpr int kCellCount = kSide * kSide;

// Widens each triangle's image box, so that rounding cannot leave out a
// triangle whose edge a line of sight only grazes. Image units (x/z).
constexpr double kMargin = 1e-9;

// Cell along one axis. Compared as double before the cast, because a point
// just in front of the eye can project far outside the int range.
int clampedCell(double offset, double cellsPerUnit) {
  const double f = std::floor(offset * cellsPerUnit);
  if (!(f > 0.0)) {
    return 0;
  }
  if (f >= kSide - 1) {
    return kSide - 1;
  }
  return static_cast<int>(f);
}

}  // namespace

ImageGrid::ImageGrid(const geometry::Pose& T_C_W, const std::vector<Eigen::Vector3d>& points_W,
                     const std::vector<const geometry::TriangleMesh*>& occluders)
    : offsets_(kCellCount + 1, 0) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  Eigen::Vector2d lo = Eigen::Vector2d::Constant(kInf);
  Eigen::Vector2d hi = Eigen::Vector2d::Constant(-kInf);
  for (const Eigen::Vector3d& p_W : points_W) {
    const Eigen::Vector3d p_C = T_C_W * p_W;
    if (p_C.z() > 0.0) {
      const Eigen::Vector2d uv = p_C.head<2>() / p_C.z();
      lo = lo.cwiseMin(uv);
      hi = hi.cwiseMax(uv);
    }
  }
  if (!(lo.x() <= hi.x())) {
    return;  // no point in front of the eye, so no cell will be asked for
  }
  lo_ = lo;
  hi_ = hi;
  for (int axis = 0; axis < 2; ++axis) {
    const double extent = hi[axis] - lo[axis];
    cellsPerUnit_[axis] = extent > 0.0 ? kSide / extent : 0.0;
  }

  // First pass: decide which cells each triangle goes to, and count per cell.
  struct Filed {
    TriangleRef ref;
    int col0, col1, row0, row1;
  };
  std::vector<Filed> filed;
  std::vector<int> counts(kCellCount, 0);
  std::vector<Eigen::Vector3d> vertices_C;
  for (int m = 0; m < static_cast<int>(occluders.size()); ++m) {
    const geometry::TriangleMesh& mesh = *occluders[m];
    vertices_C.clear();
    for (const Eigen::Vector3d& v_W : mesh.vertices) {
      vertices_C.push_back(T_C_W * v_W);
    }
    for (int t = 0; t < static_cast<int>(mesh.triangles.size()); ++t) {
      const auto& tri = mesh.triangles[t];
      int inFront = 0;
      for (int i : tri) {
        inFront += vertices_C[i].z() > 0.0 ? 1 : 0;
      }
      if (inFront == 0) {
        continue;  // wholly behind the eye, while every segment runs in front of it
      }
      if (inFront < 3) {
        unbinned_.push_back({m, t});
        continue;
      }

      Eigen::Vector2d tlo = Eigen::Vector2d::Constant(kInf);
      Eigen::Vector2d thi = Eigen::Vector2d::Constant(-kInf);
      for (int i : tri) {
        const Eigen::Vector2d uv = vertices_C[i].head<2>() / vertices_C[i].z();
        tlo = tlo.cwiseMin(uv);
        thi = thi.cwiseMax(uv);
      }
      tlo.array() -= kMargin;
      thi.array() += kMargin;
      if (thi.x() < lo_.x() || tlo.x() > hi_.x() || thi.y() < lo_.y() || tlo.y() > hi_.y()) {
        continue;  // no point is seen through it
      }

      const Filed f{{m, t},
                    clampedCell(tlo.x() - lo_.x(), cellsPerUnit_.x()),
                    clampedCell(thi.x() - lo_.x(), cellsPerUnit_.x()),
                    clampedCell(tlo.y() - lo_.y(), cellsPerUnit_.y()),
                    clampedCell(thi.y() - lo_.y(), cellsPerUnit_.y())};
      for (int r = f.row0; r <= f.row1; ++r) {
        for (int c = f.col0; c <= f.col1; ++c) {
          ++counts[r * kSide + c];
        }
      }
      filed.push_back(f);
    }
  }

  // Second pass: turn counts into offsets, then write each triangle into its cells.
  for (int c = 0; c < kCellCount; ++c) {
    offsets_[c + 1] = offsets_[c] + counts[c];
  }
  refs_.resize(offsets_.back());
  std::vector<int> next(offsets_.begin(), offsets_.end() - 1);
  for (const Filed& f : filed) {
    for (int r = f.row0; r <= f.row1; ++r) {
      for (int c = f.col0; c <= f.col1; ++c) {
        refs_[next[r * kSide + c]++] = f.ref;
      }
    }
  }
}

int ImageGrid::cellIndex(double u, double v) const {
  return clampedCell(v - lo_.y(), cellsPerUnit_.y()) * kSide +
         clampedCell(u - lo_.x(), cellsPerUnit_.x());
}

ImageGrid::Range ImageGrid::cellFor(const Eigen::Vector3d& p_C) const {
  const int c = cellIndex(p_C.x() / p_C.z(), p_C.y() / p_C.z());
  return {refs_.data() + offsets_[c], refs_.data() + offsets_[c + 1]};
}

}  // namespace ofa::perception
