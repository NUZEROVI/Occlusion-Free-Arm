# Poses, meshes, primitives, ray intersection. Depends on Eigen only.
ofa_add_library(geometry
  SOURCES
    src/pose.cpp
    src/grid_mesh.cpp
    src/ray_triangle.cpp
  PUBLIC_DEPS
    Eigen3::Eigen
)

ofa_add_test(geometry
  SOURCES
    tests/test_pose.cpp
    tests/test_grid_mesh.cpp
    tests/test_ray_triangle.cpp
  DEPS
    ofa::geometry
)
