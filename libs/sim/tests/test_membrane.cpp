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

const Pose kAtFreeEdge = fingersDownAt({0.4, 0.2, 0.0});  // on vertex (4, 2)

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
  EXPECT_EQ(m.grasp(kAtFreeEdge, 0.15), 6);
  EXPECT_TRUE(m.isGrasped());

  const Vector3d up(0.0, 0.0, 0.3);
  m.follow(shifted(kAtFreeEdge, up));
  const std::set<int> expected{at(4, 2), at(3, 2), at(4, 1), at(4, 3), at(3, 1), at(3, 3)};
  EXPECT_EQ(movedBy(m, up), expected);
}

TEST(MembraneGrasp, SkipsPinnedVertices) {
  Membrane m(restSheet(), pinnedEdge());

  const Pose onPinnedEdge = fingersDownAt({0.0, 0.2, 0.0});
  EXPECT_EQ(m.grasp(onPinnedEdge, 0.15), 3);

  const Vector3d up(0.0, 0.0, 0.3);
  m.follow(shifted(onPinnedEdge, up));
  const std::set<int> expected{at(1, 1), at(1, 2), at(1, 3)};
  EXPECT_EQ(movedBy(m, up), expected);
}

TEST(MembraneGrasp, NothingInReachGraspsNothing) {
  Membrane m(restSheet(), pinnedEdge());

  const Pose above = fingersDownAt({0.2, 0.2, 0.2});
  EXPECT_EQ(m.grasp(above, 0.15), 0);
  EXPECT_FALSE(m.isGrasped());

  m.follow(shifted(above, {0.0, 0.0, 0.3}));
  EXPECT_EQ(m.mesh().vertices, restSheet().vertices);
}

TEST(MembraneFollow, GraspedVerticesKeepTheirPlaceInTheGripperFrame) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_EQ(m.grasp(kAtFreeEdge, 0.15), 6);

  const Pose moved = turnedAndShifted(kAtFreeEdge);
  m.follow(moved);

  const TriangleMesh rest = restSheet();
  for (int k : {at(4, 2), at(3, 2), at(4, 1), at(4, 3), at(3, 1), at(3, 3)}) {
    const Vector3d p_G_atGrasp = kAtFreeEdge.inverse() * rest.vertices[k];
    const Vector3d p_G_now = moved.inverse() * m.mesh().vertices[k];
    EXPECT_LT((p_G_now - p_G_atGrasp).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneFollow, PinnedVerticesNeverMove) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kAtFreeEdge, 0.15), 0);

  m.follow(turnedAndShifted(kAtFreeEdge));

  const TriangleMesh rest = restSheet();
  for (int k : pinnedEdge()) {
    EXPECT_EQ(m.mesh().vertices[k], rest.vertices[k]) << "vertex " << k;
  }
}

TEST(MembraneFollow, OtherVerticesMovePartOfTheWay) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_EQ(m.grasp(kAtFreeEdge, 0.05), 1);  // vertex (4, 2) only

  const Vector3d pull(-0.2, 0.0, 0.3);
  m.follow(shifted(kAtFreeEdge, pull));

  // w = dPinned / (dPinned + dGrasped) on the rest sheet.
  const TriangleMesh rest = restSheet();
  const auto moved = [&](int k) { return m.mesh().vertices[k] - rest.vertices[k]; };
  EXPECT_LT((moved(at(2, 2)) - 0.5 * pull).norm(), kTol);         // 0.2 / (0.2 + 0.2)
  EXPECT_LT((moved(at(1, 2)) - 0.25 * pull).norm(), kTol);        // 0.1 / (0.1 + 0.3)
  EXPECT_LT((moved(at(4, 0)) - (2.0 / 3.0) * pull).norm(), kTol);  // 0.4 / (0.4 + 0.2)

  for (int i = 1; i < kSide; ++i) {
    for (int j = 0; j < kSide; ++j) {
      if (at(i, j) == at(4, 2)) {
        continue;
      }
      const double w = moved(at(i, j)).dot(pull) / pull.squaredNorm();
      EXPECT_LT((moved(at(i, j)) - w * pull).norm(), kTol) << "(" << i << ", " << j << ")";
      EXPECT_GT(w, 0.0) << "(" << i << ", " << j << ")";
      EXPECT_LT(w, 1.0) << "(" << i << ", " << j << ")";
    }
  }
}

TEST(MembraneFollow, StayingAtTheGraspPoseChangesNothing) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kAtFreeEdge, 0.15), 0);

  m.follow(kAtFreeEdge);

  const TriangleMesh rest = restSheet();
  for (std::size_t k = 0; k < rest.vertices.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - rest.vertices[k]).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneFollow, DependsOnlyOnTheLatestPose) {
  Membrane direct(restSheet(), pinnedEdge());
  Membrane stepwise(restSheet(), pinnedEdge());
  ASSERT_GT(direct.grasp(kAtFreeEdge, 0.15), 0);
  ASSERT_GT(stepwise.grasp(kAtFreeEdge, 0.15), 0);

  const Pose last = turnedAndShifted(kAtFreeEdge);
  direct.follow(last);
  stepwise.follow(shifted(kAtFreeEdge, {0.0, 0.0, 0.2}));
  stepwise.follow(shifted(kAtFreeEdge, {-0.2, 0.1, 0.1}));
  stepwise.follow(last);

  for (std::size_t k = 0; k < direct.mesh().vertices.size(); ++k) {
    EXPECT_LT((stepwise.mesh().vertices[k] - direct.mesh().vertices[k]).norm(), kTol)
        << "vertex " << k;
  }
}

TEST(MembraneFollow, DoesNothingUntilGrasped) {
  Membrane m(restSheet(), pinnedEdge());

  m.follow(turnedAndShifted(kAtFreeEdge));

  EXPECT_EQ(m.mesh().vertices, restSheet().vertices);
}

TEST(MembraneFollow, WithNothingPinnedTheSheetMovesRigidly) {
  Membrane m(restSheet(), {});
  ASSERT_EQ(m.grasp(kAtFreeEdge, 0.05), 1);

  const Pose moved = turnedAndShifted(kAtFreeEdge);
  m.follow(moved);

  const TriangleMesh rest = restSheet();
  const Pose carried = moved * kAtFreeEdge.inverse();
  for (std::size_t k = 0; k < rest.vertices.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - carried * rest.vertices[k]).norm(), kTol) << "vertex " << k;
  }
}

TEST(MembraneRelease, KeepsTheShapeAndStopsFollowing) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kAtFreeEdge, 0.15), 0);
  const Pose lifted = shifted(kAtFreeEdge, {-0.1, 0.0, 0.2});
  m.follow(lifted);
  const std::vector<Vector3d> atRelease = m.mesh().vertices;

  m.release();
  m.follow(turnedAndShifted(lifted));

  EXPECT_FALSE(m.isGrasped());
  EXPECT_EQ(m.mesh().vertices, atRelease);
}

TEST(MembraneRelease, GraspingAgainStartsFromTheCurrentShape) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kAtFreeEdge, 0.15), 0);
  const Pose lifted = shifted(kAtFreeEdge, {0.0, 0.0, 0.2});
  m.follow(lifted);
  m.release();
  const std::vector<Vector3d> atRelease = m.mesh().vertices;

  // Vertex (4, 2) was carried to the TCP, so it is in reach again.
  ASSERT_GT(m.grasp(lifted, 0.05), 0);
  m.follow(lifted);
  for (std::size_t k = 0; k < atRelease.size(); ++k) {
    EXPECT_LT((m.mesh().vertices[k] - atRelease[k]).norm(), kTol) << "vertex " << k;
  }

  // Weights come from the rest sheet: vertex (2, 2) is 0.2 from both the
  // pinned edge and vertex (4, 2) there, so it follows half of the pull.
  m.follow(shifted(lifted, {0.0, 0.0, 0.1}));
  EXPECT_NEAR(m.mesh().vertices[at(4, 2)].z(), 0.3, kTol);
  EXPECT_NEAR(m.mesh().vertices[at(2, 2)].z() - atRelease[at(2, 2)].z(), 0.05, kTol);
}

TEST(MembraneRelease, TrianglesNeverChange) {
  Membrane m(restSheet(), pinnedEdge());
  ASSERT_GT(m.grasp(kAtFreeEdge, 0.15), 0);
  m.follow(turnedAndShifted(kAtFreeEdge));
  m.release();

  EXPECT_EQ(m.mesh().triangles, restSheet().triangles);
}

TEST(MembraneReach, MeasuresToTheCurrentShape) {
  Membrane m(restSheet(), pinnedEdge());
  EXPECT_NEAR(m.distanceToNearestFree({0.4, 0.2, 0.05}), 0.05, kTol);

  ASSERT_EQ(m.grasp(kAtFreeEdge, 0.15), 6);
  m.follow(shifted(kAtFreeEdge, {0.0, 0.0, 0.3}));
  m.release();
  EXPECT_NEAR(m.distanceToNearestFree({0.4, 0.2, 0.35}), 0.05, kTol);
}

TEST(MembraneReach, PinnedVerticesDoNotCount) {
  const Membrane m(restSheet(), pinnedEdge());

  EXPECT_NEAR(m.distanceToNearestFree({0.0, 0.2, 0.0}), 0.1, kTol);  // on pinned (0, 2)
}

TEST(MembraneReach, GraspBindsSomethingExactlyWhenTheNearestIsInReach) {
  struct Case {
    Vector3d tcp;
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
    EXPECT_EQ(m.distanceToNearestFree(c.tcp) <= c.radius, c.inReach) << c.tcp.transpose();
    EXPECT_EQ(m.grasp(fingersDownAt(c.tcp), c.radius) > 0, c.inReach) << c.tcp.transpose();
  }
}

TEST(MembraneReach, WithEveryVertexPinnedNothingIsInReach) {
  std::vector<int> all(kSide * kSide);
  std::iota(all.begin(), all.end(), 0);
  const Membrane m(restSheet(), all);

  EXPECT_TRUE(std::isinf(m.distanceToNearestFree({0.2, 0.2, 0.0})));
}
