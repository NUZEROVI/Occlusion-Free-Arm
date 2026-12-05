#include <cstdio>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "ofa/viz/mesh_io.h"

using ofa::viz::readPlyMesh;

namespace {

// Writes `text` to a file in the test temp folder and deletes it again.
class TempFile {
 public:
  TempFile(const std::string& name, const std::string& text)
      : path_(::testing::TempDir() + name) {
    std::ofstream(path_) << text;
  }
  ~TempFile() { std::remove(path_.c_str()); }
  const std::string& path() const { return path_; }

 private:
  std::string path_;
};

const std::string kHeader =
    "ply\n"
    "format ascii 1.0\n"
    "element vertex 5\n"
    "property float x\n"
    "property float y\n"
    "property float z\n";

// A tetrahedron whose faces point outward, plus vertex 4, which no face uses.
// The coordinates are exact in float.
const std::string kTetrahedron = kHeader +
                                 "element face 4\n"
                                 "property list uchar int vertex_indices\n"
                                 "end_header\n"
                                 "0.5 -0.25 0\n"
                                 "1.5 -0.25 0\n"
                                 "0.5 0.75 0\n"
                                 "0.5 -0.25 2\n"
                                 "9 9 9\n"
                                 "3 0 2 1\n"
                                 "3 0 1 3\n"
                                 "3 0 3 2\n"
                                 "3 1 2 3\n";

}  // namespace

TEST(MeshIo, ReadsVerticesAndTrianglesInFileOrder) {
  const TempFile file("ofa_tetrahedron.ply", kTetrahedron);

  const auto mesh = readPlyMesh(file.path());

  ASSERT_TRUE(mesh.has_value());
  const std::vector<Eigen::Vector3d> vertices{
      {0.5, -0.25, 0}, {1.5, -0.25, 0}, {0.5, 0.75, 0}, {0.5, -0.25, 2}, {9, 9, 9}};
  const std::vector<std::array<int, 3>> triangles{{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
  EXPECT_EQ(mesh->vertices, vertices);
  EXPECT_EQ(mesh->triangles, triangles);
}

TEST(MeshIo, MissingFileGivesNothing) {
  EXPECT_FALSE(readPlyMesh(::testing::TempDir() + "ofa_no_such_file.ply").has_value());
}

TEST(MeshIo, NotAPlyFileGivesNothing) {
  const TempFile file("ofa_not_a_mesh.ply", "solid cube\nendsolid cube\n");

  EXPECT_FALSE(readPlyMesh(file.path()).has_value());
}

TEST(MeshIo, PointsWithoutFacesGiveNothing) {
  const TempFile file("ofa_points_only.ply", kHeader +
                                                 "end_header\n"
                                                 "0 0 0\n1 0 0\n0 1 0\n0 0 1\n1 1 1\n");

  EXPECT_FALSE(readPlyMesh(file.path()).has_value());
}

TEST(MeshIo, QuadFaceGivesNothing) {
  const TempFile file("ofa_quad.ply", kHeader +
                                          "element face 1\n"
                                          "property list uchar int vertex_indices\n"
                                          "end_header\n"
                                          "0 0 0\n1 0 0\n1 1 0\n0 1 0\n5 5 5\n"
                                          "4 0 1 2 3\n");

  EXPECT_FALSE(readPlyMesh(file.path()).has_value());
}
