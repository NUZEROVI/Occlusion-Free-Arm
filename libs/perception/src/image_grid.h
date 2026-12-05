#pragma once

#include <vector>

#include <Eigen/Core>

#include "ofa/geometry/pose.h"
#include "ofa/geometry/triangle_mesh.h"

namespace ofa::perception {

struct TriangleRef {
  int mesh;      // index into the occluder list
  int triangle;  // index into that mesh's triangles
};

// Occluder triangles sorted by where they appear in the camera image, so that
// a segment from the eye only needs the triangles of one cell: wherever it
// meets a triangle, that point lies on the same line of sight as the
// segment's far end. Image position is (x/z, y/z) in frame C. The grid spans
// the image box of the given points; a triangle is filed under every cell its
// image box touches. After Haines and Greenberg, "The Light Buffer: A
// Shadow-Testing Accelerator", IEEE CG&A 1986.
class ImageGrid {
 public:
  struct Range {
    const TriangleRef* first;
    const TriangleRef* last;
    const TriangleRef* begin() const { return first; }
    const TriangleRef* end() const { return last; }
  };

  // Points behind the eye (z_C <= 0) do not shape the grid.
  ImageGrid(const geometry::Pose& T_C_W, const std::vector<Eigen::Vector3d>& points_W,
            const std::vector<const geometry::TriangleMesh*>& occluders);

  // Triangles that may cross the segment from the eye to p_C, one of the
  // points given above that lies in front of the eye.
  Range cellFor(const Eigen::Vector3d& p_C) const;

  // Triangles reaching across z_C = 0. Their image is unbounded, so every
  // segment has to check them as well.
  const std::vector<TriangleRef>& unbinned() const { return unbinned_; }

 private:
  int cellIndex(double u, double v) const;

  Eigen::Vector2d lo_ = Eigen::Vector2d::Zero();  // image box of the points
  Eigen::Vector2d hi_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d cellsPerUnit_ = Eigen::Vector2d::Zero();
  std::vector<int> offsets_;  // cell c holds refs_[offsets_[c], offsets_[c + 1])
  std::vector<TriangleRef> refs_;
  std::vector<TriangleRef> unbinned_;
};

}  // namespace ofa::perception
