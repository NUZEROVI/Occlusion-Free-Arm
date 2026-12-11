#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "ofa/geometry/grid_mesh.h"
#include "ofa/geometry/pose.h"
#include "ofa/geometry/ray_triangle.h"
#include "ofa/geometry/sphere_mesh.h"
#include "ofa/perception/visibility.h"

using ofa::geometry::makeSphereMesh;
using ofa::geometry::TriangleMesh;
using ofa::perception::isInFrustum;
using ofa::perception::measureVisibility;
using ofa::perception::ObserverCamera;
using ofa::perception::sampleSurface;
using ofa::perception::selectReferencePoints;
using ofa::perception::SurfaceSample;
using ofa::perception::Visibility;

namespace {

const Eigen::Vector3d kEye_W(0.4, -1.2, 0.9);
const Eigen::Vector3d kUp_W(0.0, 0.0, 1.0);

ObserverCamera cameraLookingAt(const Eigen::Vector3d& target_W) {
  ObserverCamera cam;
  cam.T_W_C = ofa::geometry::lookAt(kEye_W, target_W, kUp_W);
  return cam;
}

TriangleMesh merged(const TriangleMesh& a, const TriangleMesh& b) {
  TriangleMesh out = a;
  const int offset = static_cast<int>(a.vertices.size());
  out.vertices.insert(out.vertices.end(), b.vertices.begin(), b.vertices.end());
  for (const auto& t : b.triangles) {
    out.triangles.push_back({t[0] + offset, t[1] + offset, t[2] + offset});
  }
  return out;
}

int countNear(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector3d& centre,
              double radius) {
  int n = 0;
  for (const auto& p : points) {
    n += (p - centre).norm() <= radius + 1e-9 ? 1 : 0;
  }
  return n;
}

}  // namespace

// From distance d a sphere of radius r shows a cap of (1 - r/d) / 2 of its area,
// whose centroid lies (r + r^2/d) / 2 from the centre towards the eye.
TEST(ReferencePoints, KeepTheCapFacingTheCamera) {
  const Eigen::Vector3d centre_W(-0.15, 0.45, 0.15);
  const double r = 0.15;
  const auto target = makeSphereMesh(centre_W, r, 12, 16);
  const auto samples = sampleSurface(target, 3000, 11);
  const auto cam = cameraLookingAt(centre_W);

  const auto kept_W = selectReferencePoints(cam, target, samples);

  const double d = (kEye_W - centre_W).norm();
  // Sampling noise is about 0.009 here; the facets add a little more.
  EXPECT_NEAR(static_cast<double>(kept_W.size()) / samples.size(), (1.0 - r / d) / 2.0, 0.03);

  // A facet that faces the eye may reach slightly past the true boundary, so
  // single points can lie a little behind the centre; their mean cannot.
  Eigen::Vector3d centroid_W = Eigen::Vector3d::Zero();
  for (const auto& p_W : kept_W) {
    centroid_W += p_W / static_cast<double>(kept_W.size());
  }
  const Eigen::Vector3d towardEye_W = (kEye_W - centre_W) / d;
  EXPECT_NEAR((centroid_W - centre_W).dot(towardEye_W), (r + r * r / d) / 2.0, 0.1 * r);

  std::size_t next = 0;
  for (const auto& p_W : kept_W) {
    while (next < samples.size() && samples[next].point != p_W) {
      ++next;
    }
    ASSERT_LT(next, samples.size()) << "kept points must be sample points, in order";
    ++next;
  }
}

// Seen from the eye the small sphere fits entirely behind the big one, yet half
// of it faces the camera: only the ray test removes it.
TEST(ReferencePoints, DropWhatAnotherPartOfTheTargetHides) {
  const Eigen::Vector3d dir_W = (Eigen::Vector3d(0.0, 0.5, 0.2) - kEye_W).normalized();
  const Eigen::Vector3d frontCentre_W = kEye_W + 1.0 * dir_W;
  const Eigen::Vector3d backCentre_W = kEye_W + 1.6 * dir_W;
  const double frontR = 0.15;
  const double backR = 0.08;  // seen under 0.05 rad, the front one under 0.15 rad

  const auto target = merged(makeSphereMesh(frontCentre_W, frontR, 10, 12),
                             makeSphereMesh(backCentre_W, backR, 10, 12));
  const auto samples = sampleSurface(target, 2000, 12);
  const auto cam = cameraLookingAt(frontCentre_W);

  int backFacing = 0;
  for (const SurfaceSample& s : samples) {
    if ((s.point - backCentre_W).norm() <= backR + 1e-9 && s.normal.dot(kEye_W - s.point) > 0.0) {
      ++backFacing;
    }
  }
  ASSERT_GT(backFacing, 50) << "the test needs back points that face the camera";

  const auto kept_W = selectReferencePoints(cam, target, samples);
  EXPECT_EQ(countNear(kept_W, backCentre_W, backR), 0);
  EXPECT_GT(countNear(kept_W, frontCentre_W, frontR), 0);
}

// A back sphere larger in view than the front one shows a ring around it.
TEST(ReferencePoints, KeepWhatSticksOutFromBehind) {
  const Eigen::Vector3d dir_W = (Eigen::Vector3d(0.0, 0.5, 0.2) - kEye_W).normalized();
  const Eigen::Vector3d frontCentre_W = kEye_W + 1.0 * dir_W;
  const Eigen::Vector3d backCentre_W = kEye_W + 1.6 * dir_W;
  const double backR = 0.4;  // seen under 0.25 rad, the front one under 0.15 rad

  const auto target = merged(makeSphereMesh(frontCentre_W, 0.15, 10, 12),
                             makeSphereMesh(backCentre_W, backR, 10, 12));
  const auto samples = sampleSurface(target, 2000, 13);
  auto cam = cameraLookingAt(frontCentre_W);
  cam.verticalFovRad = 1.2;  // wide enough for the whole back sphere

  int backFacing = 0;
  for (const SurfaceSample& s : samples) {
    if ((s.point - backCentre_W).norm() <= backR + 1e-9 && s.normal.dot(kEye_W - s.point) > 0.0) {
      ++backFacing;
    }
  }

  const int backKept = countNear(selectReferencePoints(cam, target, samples), backCentre_W, backR);
  EXPECT_GT(backKept, 0);
  EXPECT_LT(backKept, backFacing);
}

TEST(ReferencePoints, NoneWhenTheTargetIsBehindTheCamera) {
  const Eigen::Vector3d centre_W(-0.15, 0.45, 0.15);
  const auto target = makeSphereMesh(centre_W, 0.15, 12, 16);
  const auto samples = sampleSurface(target, 1000, 14);
  const auto cam = cameraLookingAt(kEye_W + (kEye_W - centre_W));

  EXPECT_TRUE(selectReferencePoints(cam, target, samples).empty());
}

TEST(ReferencePoints, OnlyThePartInsideANarrowFrustum) {
  const Eigen::Vector3d centre_W(-0.15, 0.45, 0.15);
  const auto target = makeSphereMesh(centre_W, 0.15, 10, 12);
  const auto samples = sampleSurface(target, 2000, 15);

  const auto wideCam = cameraLookingAt(centre_W);
  auto narrowCam = wideCam;
  narrowCam.verticalFovRad = 0.08;  // about half the sphere's angular size

  const auto wide_W = selectReferencePoints(wideCam, target, samples);
  const auto narrow_W = selectReferencePoints(narrowCam, target, samples);
  EXPECT_GT(narrow_W.size(), 0u);
  EXPECT_LT(narrow_W.size(), wide_W.size() / 2);
  for (const auto& p_W : narrow_W) {
    EXPECT_TRUE(isInFrustum(narrowCam, p_W));
  }
}

namespace {

// Rectangle facing the camera, `depth` in front of the eye along +Z_C (behind
// it if negative), covering x_C in [x0, x1] and y_C in [y0, y1] at that depth.
struct Cover {
  double depth, x0, x1, y0, y1;
};

TriangleMesh coverMesh(const ObserverCamera& cam, const Cover& c) {
  const Eigen::Matrix3d R_W_C = cam.T_W_C.linear();
  ofa::geometry::GridSpec spec;
  spec.origin = cam.T_W_C * Eigen::Vector3d(c.x0, c.y0, c.depth);
  spec.sideU = (c.x1 - c.x0) * R_W_C.col(0);
  spec.sideV = (c.y1 - c.y0) * R_W_C.col(1);
  spec.countU = 5;  // several triangles, so rays also cross shared edges and diagonals
  spec.countV = 5;
  return ofa::geometry::makeGridMesh(spec);
}

// Independent of the triangles: where the segment crosses the cover's plane.
bool coverBlocks(const ObserverCamera& cam, const Cover& c, const Eigen::Vector3d& p_W) {
  const Eigen::Vector3d p_C = cam.T_W_C.inverse() * p_W;
  const double t = c.depth / p_C.z();
  if (!(t > 0.0 && t < 1.0)) {
    return false;
  }
  const double x = t * p_C.x();
  const double y = t * p_C.y();
  return x >= c.x0 && x <= c.x1 && y >= c.y0 && y <= c.y1;
}

// Reference points on a sphere seen from kEye_W, built once for the suite. The
// sphere is about 1.9 m away and 0.08 rad in radius, so at depth 1 m it spans
// about x_C, y_C in [-0.08, 0.08].
class MeasureVisibility : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    const Eigen::Vector3d centre_W(-0.15, 0.45, 0.15);
    const auto target = makeSphereMesh(centre_W, 0.15, 8, 12);
    cam_ = cameraLookingAt(centre_W);
    points_W_ = selectReferencePoints(cam_, target, sampleSurface(target, 1500, 21));
  }

  static ObserverCamera cam_;
  static std::vector<Eigen::Vector3d> points_W_;
};

ObserverCamera MeasureVisibility::cam_;
std::vector<Eigen::Vector3d> MeasureVisibility::points_W_;

}  // namespace

TEST_F(MeasureVisibility, NothingInTheWayAllClear) {
  ASSERT_GT(points_W_.size(), 400u);

  const Visibility none = measureVisibility(cam_, points_W_, {});
  EXPECT_EQ(none.clearCount, static_cast<int>(points_W_.size()));
  EXPECT_DOUBLE_EQ(none.ratio(), 1.0);
  ASSERT_EQ(none.clear.size(), points_W_.size());
  for (std::uint8_t c : none.clear) {
    EXPECT_EQ(c, 1);
  }

  const TriangleMesh aside = coverMesh(cam_, {1.0, 0.3, 0.6, -0.2, 0.2});
  EXPECT_DOUBLE_EQ(measureVisibility(cam_, points_W_, {&aside}).ratio(), 1.0);
}

TEST_F(MeasureVisibility, ACoverAcrossTheViewBlocksAll) {
  const TriangleMesh cover = coverMesh(cam_, {1.0, -0.2, 0.2, -0.2, 0.2});
  const Visibility v = measureVisibility(cam_, points_W_, {&cover});
  EXPECT_EQ(v.clearCount, 0);
  EXPECT_DOUBLE_EQ(v.ratio(), 0.0);
}

// Only what lies between the eye and the point counts.
TEST_F(MeasureVisibility, CoverBehindTheTargetOrTheEyeBlocksNothing) {
  const TriangleMesh behindTarget = coverMesh(cam_, {2.5, -0.5, 0.5, -0.5, 0.5});
  const TriangleMesh behindEye = coverMesh(cam_, {-1.0, -0.5, 0.5, -0.5, 0.5});
  EXPECT_DOUBLE_EQ(measureVisibility(cam_, points_W_, {&behindTarget}).ratio(), 1.0);
  EXPECT_DOUBLE_EQ(measureVisibility(cam_, points_W_, {&behindEye}).ratio(), 1.0);
}

TEST_F(MeasureVisibility, PartialCoversAgreeWithThePlaneCalculation) {
  const struct {
    const char* name;
    Cover cover;
  } cases[] = {
      {"left half", {1.0, -0.2, 0.0, -0.2, 0.2}},
      {"top strip", {1.0, -0.2, 0.2, -0.2, -0.04}},
      {"small square in the middle", {1.0, -0.04, 0.04, -0.04, 0.04}},
      {"bottom-right corner, nearer the eye", {0.4, 0.01, 0.2, 0.01, 0.2}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    const TriangleMesh mesh = coverMesh(cam_, c.cover);
    const Visibility v = measureVisibility(cam_, points_W_, {&mesh});

    int clear = 0;
    for (std::size_t k = 0; k < points_W_.size(); ++k) {
      const bool expectClear = !coverBlocks(cam_, c.cover, points_W_[k]);
      EXPECT_EQ(v.clear[k] == 1, expectClear) << "point " << k;
      clear += expectClear ? 1 : 0;
    }
    EXPECT_EQ(v.clearCount, clear);
    EXPECT_GT(v.ratio(), 0.05);
    EXPECT_LT(v.ratio(), 0.95);
  }
}

TEST_F(MeasureVisibility, BlockedIfAnyOccluderBlocks) {
  const Cover left{1.0, -0.2, 0.0, -0.2, 0.2};
  const Cover top{1.2, -0.2, 0.2, -0.2, -0.04};
  const TriangleMesh leftMesh = coverMesh(cam_, left);
  const TriangleMesh topMesh = coverMesh(cam_, top);

  const Visibility both = measureVisibility(cam_, points_W_, {&leftMesh, &topMesh});
  const Visibility onlyLeft = measureVisibility(cam_, points_W_, {&leftMesh});
  const Visibility onlyTop = measureVisibility(cam_, points_W_, {&topMesh});
  for (std::size_t k = 0; k < points_W_.size(); ++k) {
    EXPECT_EQ(both.clear[k], onlyLeft.clear[k] & onlyTop.clear[k]) << "point " << k;
  }
  EXPECT_LT(both.clearCount, onlyLeft.clearCount);
  EXPECT_LT(both.clearCount, onlyTop.clearCount);
}

TEST(MeasureVisibilityEmpty, NoReferencePointsGiveRatioZero) {
  const ObserverCamera cam;
  const Visibility v = measureVisibility(cam, {}, {});
  EXPECT_TRUE(v.clear.empty());
  EXPECT_EQ(v.clearCount, 0);
  EXPECT_EQ(v.ratio(), 0.0);
}

namespace {

// The definition of blocked, with no grid: every triangle of every occluder.
std::vector<std::uint8_t> clearByCheckingEveryTriangle(
    const Eigen::Vector3d& eye, const std::vector<Eigen::Vector3d>& points,
    const std::vector<const TriangleMesh*>& occluders) {
  std::vector<std::uint8_t> clear;
  for (const auto& p : points) {
    bool blocked = false;
    for (const TriangleMesh* mesh : occluders) {
      for (const auto& t : mesh->triangles) {
        const auto hit = ofa::geometry::intersectRayTriangle(
            eye, p - eye, mesh->vertices[t[0]], mesh->vertices[t[1]], mesh->vertices[t[2]]);
        blocked = blocked || (hit && *hit < 1.0);
      }
    }
    clear.push_back(blocked ? 0 : 1);
  }
  return clear;
}

// A crumpled sheet at any tilt, centred within `offAxis` of the viewing axis at
// a depth in [nearest, farthest]. Near the eye some triangles cross z_C = 0.
TriangleMesh randomSheet(std::mt19937& rng, const ObserverCamera& cam, double offAxis,
                         double nearest, double farthest) {
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  std::normal_distribution<double> crumple(0.0, 0.01);
  // Returns a vector: with `auto`, the result would be an Eigen expression that
  // still refers to the temporary from normalized().
  const auto randomSide = [&]() -> Eigen::Vector3d {
    const double length = 0.35 + 0.25 * unit(rng);
    return Eigen::Vector3d(unit(rng), unit(rng), unit(rng)).normalized() * length;
  };
  ofa::geometry::GridSpec spec;
  spec.sideU = randomSide();
  spec.sideV = randomSide();
  const double depth = nearest + (farthest - nearest) * 0.5 * (unit(rng) + 1.0);
  const Eigen::Vector3d centre_C(offAxis * unit(rng), offAxis * unit(rng), depth);
  spec.origin = centre_C - 0.5 * (spec.sideU + spec.sideV);
  spec.countU = 5;
  spec.countV = 5;
  TriangleMesh sheet = ofa::geometry::makeGridMesh(spec);  // in C, moved to W below
  for (auto& v : sheet.vertices) {
    v = cam.T_W_C * (v + Eigen::Vector3d(crumple(rng), crumple(rng), crumple(rng)));
  }
  return sheet;
}

int countClear(const std::vector<std::uint8_t>& clear) {
  int n = 0;
  for (std::uint8_t c : clear) {
    n += c;
  }
  return n;
}

}  // namespace

TEST_F(MeasureVisibility, AgreesWithCheckingEveryTriangleOnRandomSheets) {
  std::mt19937 rng(31);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  const Eigen::Vector3d eye_W = cam_.T_W_C.translation();

  // Reference points plus loose points anywhere around the camera, some behind it.
  std::vector<Eigen::Vector3d> points_W(points_W_.begin(), points_W_.begin() + 300);
  for (int k = 0; k < 100; ++k) {
    points_W.push_back(cam_.T_W_C * Eigen::Vector3d(unit(rng), unit(rng), 0.5 + 1.5 * unit(rng)));
  }

  int partial = 0;
  int crossingAndBlocking = 0;  // triangles across z_C = 0 that block some point
  const Eigen::Isometry3d T_C_W = cam_.T_W_C.inverse();
  for (int scene = 0; scene < 20; ++scene) {
    const TriangleMesh a = randomSheet(rng, cam_, 0.1, 0.3, 2.3);
    const TriangleMesh b = scene % 2 == 0 ? randomSheet(rng, cam_, 0.02, -0.1, 0.1)
                                          : randomSheet(rng, cam_, 0.1, 0.3, 2.3);
    const std::vector<const TriangleMesh*> occluders{&a, &b};

    const auto expected = clearByCheckingEveryTriangle(eye_W, points_W, occluders);
    const Visibility v = measureVisibility(cam_, points_W, occluders);
    ASSERT_EQ(v.clear.size(), points_W.size());
    for (std::size_t k = 0; k < points_W.size(); ++k) {
      EXPECT_EQ(v.clear[k], expected[k]) << "scene " << scene << ", point " << k;
    }
    EXPECT_EQ(v.clearCount, countClear(expected)) << "scene " << scene;

    const int clear = countClear(expected);
    partial += (clear > 0 && clear < static_cast<int>(points_W.size())) ? 1 : 0;
    for (const TriangleMesh* m : occluders) {
      for (const auto& t : m->triangles) {
        int front = 0;
        for (int i : t) {
          front += (T_C_W * m->vertices[i]).z() > 0.0 ? 1 : 0;
        }
        if (front == 1 || front == 2) {
          TriangleMesh one;
          one.vertices = {m->vertices[t[0]], m->vertices[t[1]], m->vertices[t[2]]};
          one.triangles = {{0, 1, 2}};
          crossingAndBlocking += countClear(clearByCheckingEveryTriangle(eye_W, points_W, {&one})) <
                                         static_cast<int>(points_W.size())
                                     ? 1
                                     : 0;
        }
      }
    }
  }
  EXPECT_GE(partial, 12) << "most scenes should block some points but not all";
  EXPECT_GE(crossingAndBlocking, 5) << "triangles reaching behind the eye should block points";
}

// One corner behind the eye, the rest in front: the triangle has no bounded
// image, yet it blocks the points whose segments it crosses. In the second
// case the corner behind the eye projects to (3, 0), so a box around the
// projected corners would miss every point, though the triangle crosses the
// viewing axis at depth 0.2.
TEST_F(MeasureVisibility, TriangleReachingBehindTheEyeStillBlocks) {
  const std::array<std::array<Eigen::Vector3d, 3>, 2> corners_C{{
      {{{-0.5, -0.5, -0.4}, {0.6, -0.5, 1.5}, {-0.5, 0.6, 1.5}}},
      {{{-0.3, 0.0, -0.1}, {0.3, -0.3, 0.5}, {0.3, 0.3, 0.5}}},
  }};
  for (std::size_t c = 0; c < corners_C.size(); ++c) {
    SCOPED_TRACE("triangle " + std::to_string(c));
    TriangleMesh tri;
    for (const auto& v_C : corners_C[c]) {
      tri.vertices.push_back(cam_.T_W_C * v_C);
    }
    tri.triangles = {{0, 1, 2}};

    const Visibility v = measureVisibility(cam_, points_W_, {&tri});
    const auto expected = clearByCheckingEveryTriangle(cam_.T_W_C.translation(), points_W_, {&tri});
    for (std::size_t k = 0; k < points_W_.size(); ++k) {
      EXPECT_EQ(v.clear[k], expected[k]) << "point " << k;
    }
    EXPECT_LT(countClear(expected), static_cast<int>(points_W_.size()));
  }
}

// Points behind the eye have no image position at all; they are still answered.
TEST_F(MeasureVisibility, PointsBehindTheEyeAreChecked) {
  const std::vector<Eigen::Vector3d> behind_W{cam_.T_W_C * Eigen::Vector3d(0.0, 0.0, -2.0),
                                            cam_.T_W_C * Eigen::Vector3d(0.5, 0.0, -2.0)};
  const TriangleMesh wall = coverMesh(cam_, {-1.0, -0.1, 0.1, -0.1, 0.1});

  const Visibility v = measureVisibility(cam_, behind_W, {&wall});
  EXPECT_EQ(v.clear[0], 0);  // straight back through the wall
  EXPECT_EQ(v.clear[1], 1);  // passes beside it
}
