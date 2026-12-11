#include <cmath>
#include <numeric>
#include <set>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "ofa/geometry/grid_mesh.h"
#include "ofa/sim/membrane.h"

using Eigen::Vector3d;
using ofa::geometry::gridIndex;
using ofa::geometry::Pose;
using ofa::geometry::TriangleMesh;
using ofa::sim::Membrane;

namespace {

constexpr double kTol = 1e-12;
constexpr int kSide = 5;  // vertex (i, j) at (0.1 i, 0.1 j, 0)

TriangleMesh restSheet() {
  ofa::geometry::GridSpec spec;
  spec.sideU = Vector3d(0.4, 0.0, 0.0);
  spec.sideV = Vector3d(0.0, 0.4, 0.0);
  spec.countU = kSide;
  spec.countV = kSide;
  return ofa::geometry::makeGridMesh(spec);
}

int at(int i, int j) { return gridIndex(i, j, kSide); }

// The edge i = 0 is pinned.
std::vector<int> pinnedEdge() {
  std::vector<int> pinned;
  for (int j = 0; j < kSide; ++j) {
    pinned.push_back(at(0, j));
  }
  return pinned;
}

// TCP at `tcp_W`, fingers pointing down (+Z_G = -Z_W), opening along X_W.
Pose fingersDownAt(const Vector3d& tcp_W) {
  Pose T_W_G = Pose::Identity();
  T_W_G.linear() = Vector3d(1.0, -1.0, -1.0).asDiagonal();
  T_W_G.translation() = tcp_W;
  return T_W_G;
}

Pose shifted(const Pose& T_W_G, const Vector3d& by_W) {
  return Eigen::Translation3d(by_W) * T_W_G;
}

// A move with both a turn and a shift, so that rotation errors show.
Pose turnedAndShifted(const Pose& T_W_G) {
  const Eigen::AngleAxisd turn(0.7, Vector3d(1.0, 2.0, 3.0).normalized());
  return Eigen::Translation3d(-0.3, 0.1, 0.25) * turn * T_W_G;
}

const Pose kT_W_G_atFreeEdge = fingersDownAt({0.4, 0.2, 0.0});  // on vertex (4, 2)

// Vertices that moved by exactly `by_W` from the rest sheet.
std::set<int> movedBy(const Membrane& m, const Vector3d& by_W) {
  const TriangleMesh rest = restSheet();
  std::set<int> moved;
  for (int k = 0; k < static_cast<int>(rest.vertices.size()); ++k) {
    if ((m.mesh().vertices[k] - rest.vertices[k] - by_W).norm() < kTol) {
      moved.insert(k);
    }
  }
  return moved;
}

}  // namespace

TEST(MembraneGrasp, BindsUnpinnedVerticesWithinTheRadius) {
  Membrane m(restSheet(), pinnedEdge());

  // 0.1 to the four neighbours, 0.141 to two diagonals inside the sheet, 0.2 beyond.
  EXPECT_EQ(m.grasp(kT_W_G_atFreeEdge, 0.15), 6);
  EXPECT_TRUE(m.isGrasped());

  const Vector3d up_W(0.0, 0.0, 0.3);
  m.follow(shifted(kT_W_G_atFreeEdge, up_W));
  const std::set<int> expected{at(4, 2), at(3, 2), at(4, 1), at(4, 3), at(3, 1), at(3, 3)};
  EXPECT_EQ(movedBy(m, up_W), expected);
}

TEST(MembraneGrasp, SkipsPinnedVertices) {
  Membrane m(restSheet(), pinnedEdge());

  const Pose T_W_G_onPinnedEdge = fingersDownAt({0.0, 0.2, 0.0});
  EXPECT_EQ(m.grasp(T_W_G_onPinnedEdge, 0.15), 3);

  const Vector3d up_W(0.0, 0.0, 0.3);
  m.follow(shifted(T_W_G_onPinnedEdge, up_W));
  const std::set<int> expected{at(1, 1), at(1, 2), at(1, 3)};
  EXPECT_EQ(movedBy(m, up_W), expected);
}

TEST(MembraneGrasp, NothingInReachGraspsNothing) {
  Membrane m(restSheet(), pinnedEdge());

  const Pose T_W_G_above = fingersDownAt({0.2, 0.2, 0.2});
  EXPECT_EQ(m.grasp(T_W_G_above, 0.15), 0);
  EXPECT_FALSE(m.isGrasped());

  m.follow(shifted(T_W_G_above, {0.0, 0.0, 0.3}));
  EXPECT_EQ(m.mesh().vertices, restSheet().vertices);
}

TEST(MembraneFollow, GraspedVerticesKeepTheirPlaceInTheGripperFrame) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_EQ(m.grasp(kT_W_G_atFreeEdge, 0.15), 6);

  const Pose T_W_G_moved = turnedAndShifted(kT_W_G_atFreeEdge);
  m.follow(T_W_G_moved);

  const TriangleMesh rest = restSheet();
  for (int k : {at(4, 2), at(3, 2), at(4, 1), at(4, 3), at(3, 1), at(3, 3)}) {
    const Vector3d p_G_atGrasp = kT_W_G_atFreeEdge.inverse() * rest.vertices[k];
    const Vector3d p_G_now = T_W_G_moved.inverse() * m.mesh().vertices[k];
    EXPECT_LT((p_G_now - p_G_atGrasp).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneFollow, PinnedVerticesNeverMove) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kT_W_G_atFreeEdge, 0.15), 0);

  m.follow(turnedAndShifted(kT_W_G_atFreeEdge));

  const TriangleMesh rest = restSheet();
  for (int k : pinnedEdge()) {
    EXPECT_EQ(m.mesh().vertices[k], rest.vertices[k]) << "vertex " << k;
  }
}

TEST(MembraneFollow, OtherVerticesMovePartOfTheWay) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_EQ(m.grasp(kT_W_G_atFreeEdge, 0.05), 1);  // vertex (4, 2) only

  const Vector3d pull_W(-0.2, 0.0, 0.3);
  m.follow(shifted(kT_W_G_atFreeEdge, pull_W));

  // w = dPinned / (dPinned + dGrasped) on the rest sheet.
  const TriangleMesh rest = restSheet();
  const auto moved_W = [&](int k) { return m.mesh().vertices[k] - rest.vertices[k]; };
  EXPECT_LT((moved_W(at(2, 2)) - 0.5 * pull_W).norm(), kTol);         // 0.2 / (0.2 + 0.2)
  EXPECT_LT((moved_W(at(1, 2)) - 0.25 * pull_W).norm(), kTol);        // 0.1 / (0.1 + 0.3)
  EXPECT_LT((moved_W(at(4, 0)) - (2.0 / 3.0) * pull_W).norm(), kTol);  // 0.4 / (0.4 + 0.2)

  for (int i = 1; i < kSide; ++i) {
    for (int j = 0; j < kSide; ++j) {
      if (at(i, j) == at(4, 2)) {
        continue;
      }
      const double w = moved_W(at(i, j)).dot(pull_W) / pull_W.squaredNorm();
      EXPECT_LT((moved_W(at(i, j)) - w * pull_W).norm(), kTol) << "(" << i << ", " << j << ")";
      EXPECT_GT(w, 0.0) << "(" << i << ", " << j << ")";
      EXPECT_LT(w, 1.0) << "(" << i << ", " << j << ")";
    }
  }
}

TEST(MembraneFollow, StayingAtTheGraspPoseChangesNothing) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kT_W_G_atFreeEdge, 0.15), 0);

  m.follow(kT_W_G_atFreeEdge);

  const TriangleMesh rest = restSheet();
  for (std::size_t k = 0; k < rest.vertices.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - rest.vertices[k]).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneFollow, DependsOnlyOnTheLatestPose) {
  Membrane direct(restSheet(), pinnedEdge());
  Membrane stepwise(restSheet(), pinnedEdge());
  ASSERT_GT(direct.grasp(kT_W_G_atFreeEdge, 0.15), 0);
  ASSERT_GT(stepwise.grasp(kT_W_G_atFreeEdge, 0.15), 0);

  const Pose T_W_G_last = turnedAndShifted(kT_W_G_atFreeEdge);
  direct.follow(T_W_G_last);
  stepwise.follow(shifted(kT_W_G_atFreeEdge, {0.0, 0.0, 0.2}));
  stepwise.follow(shifted(kT_W_G_atFreeEdge, {-0.2, 0.1, 0.1}));
  stepwise.follow(T_W_G_last);

  for (std::size_t k = 0; k < direct.mesh().vertices.size(); ++k) {
    EXPECT_LT((stepwise.mesh().vertices[k] - direct.mesh().vertices[k]).norm(), kTol)
        << "vertex " << k;
  }
}

TEST(MembraneFollow, DoesNothingUntilGrasped) {
  Membrane m(restSheet(), pinnedEdge());

  m.follow(turnedAndShifted(kT_W_G_atFreeEdge));

  EXPECT_EQ(m.mesh().vertices, restSheet().vertices);
}

TEST(MembraneFollow, WithNothingPinnedTheSheetMovesRigidly) {
  Membrane m(restSheet(), {});
  ASSERT_EQ(m.grasp(kT_W_G_atFreeEdge, 0.05), 1);

  const Pose T_W_G_moved = turnedAndShifted(kT_W_G_atFreeEdge);
  m.follow(T_W_G_moved);

  const TriangleMesh rest = restSheet();
  const Pose carried = T_W_G_moved * kT_W_G_atFreeEdge.inverse();
  for (std::size_t k = 0; k < rest.vertices.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - carried * rest.vertices[k]).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneRelease, KeepsTheShapeAndStopsFollowing) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kT_W_G_atFreeEdge, 0.15), 0);
  const Pose T_W_G_lifted = shifted(kT_W_G_atFreeEdge, {-0.1, 0.0, 0.2});
  m.follow(T_W_G_lifted);
  const std::vector<Vector3d> atRelease_W = m.mesh().vertices;

  m.release();
  m.follow(turnedAndShifted(T_W_G_lifted));

  EXPECT_FALSE(m.isGrasped());
  EXPECT_EQ(m.mesh().vertices, atRelease_W);
}

TEST(MembraneRelease, GraspingAgainStartsFromTheCurrentShape) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kT_W_G_atFreeEdge, 0.15), 0);
  const Pose T_W_G_lifted = shifted(kT_W_G_atFreeEdge, {0.0, 0.0, 0.2});
  m.follow(T_W_G_lifted);
  m.release();
  const std::vector<Vector3d> atRelease_W = m.mesh().vertices;

  // Vertex (4, 2) was carried to the TCP, so it is in reach again.
  ASSERT_GT(m.grasp(T_W_G_lifted, 0.05), 0);
  m.follow(T_W_G_lifted);
  for (std::size_t k = 0; k < atRelease_W.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - atRelease_W[k]).norm(), kTol) << "vertex " << k;
  }

  // Weights come from the rest sheet: vertex (2, 2) is 0.2 from both the
  // pinned edge and vertex (4, 2) there, so it follows half of the pull.
  m.follow(shifted(T_W_G_lifted, {0.0, 0.0, 0.1}));
  EXPECT_NEAR(m.mesh().vertices[at(4, 2)].z(), 0.3, kTol);
  EXPECT_NEAR(m.mesh().vertices[at(2, 2)].z() - atRelease_W[at(2, 2)].z(), 0.05, kTol);
}

TEST(MembraneRelease, TrianglesNeverChange) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kT_W_G_atFreeEdge, 0.15), 0);
  m.follow(turnedAndShifted(kT_W_G_atFreeEdge));
  m.release();

  EXPECT_EQ(m.mesh().triangles, restSheet().triangles);
}

TEST(MembraneReach, MeasuresToTheCurrentShape) {
  Membrane m(restSheet(), pinnedEdge());
  EXPECT_NEAR(m.distanceToNearestFree({0.4, 0.2, 0.05}), 0.05, kTol);

  ASSERT_EQ(m.grasp(kT_W_G_atFreeEdge, 0.15), 6);
  m.follow(shifted(kT_W_G_atFreeEdge, {0.0, 0.0, 0.3}));
  m.release();
  EXPECT_NEAR(m.distanceToNearestFree({0.4, 0.2, 0.35}), 0.05, kTol);
}

TEST(MembraneReach, PinnedVerticesDoNotCount) {
  const Membrane m(restSheet(), pinnedEdge());

  EXPECT_NEAR(m.distanceToNearestFree({0.0, 0.2, 0.0}), 0.1, kTol);  // on pinned (0, 2)
}

TEST(MembraneReach, GraspBindsSomethingExactlyWhenTheNearestIsInReach) {
  struct Case {
    Vector3d tcp_W;
    double radius;
    bool inReach;
  };
  const Case cases[] = {
      {{0.2, 0.2, 0.2}, 0.15, false},
      {{0.2, 0.2, 0.1}, 0.15, true},
      {{0.0, 0.2, 0.05}, 0.1, false},  // a pinned vertex is 0.05 away, the nearest free 0.112
      {{0.05, 0.2, 0.0}, 0.06, true},
  };
  for (const Case& c : cases) {
    Membrane m(restSheet(), pinnedEdge());
    EXPECT_EQ(m.distanceToNearestFree(c.tcp_W) <= c.radius, c.inReach) << c.tcp_W.transpose();
    EXPECT_EQ(m.grasp(fingersDownAt(c.tcp_W), c.radius) > 0, c.inReach) << c.tcp_W.transpose();
  }
}

TEST(MembraneReach, WithEveryVertexPinnedNothingIsInReach) {
  std::vector<int> all(kSide * kSide);
  std::iota(all.begin(), all.end(), 0);
  const Membrane m(restSheet(), all);

  EXPECT_TRUE(std::isinf(m.distanceToNearestFree({0.2, 0.2, 0.0})));
}
