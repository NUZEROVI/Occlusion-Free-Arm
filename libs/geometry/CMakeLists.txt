# Poses, meshes, primitives, ray intersection. Depends on Eigen only.
ofa_add_library(geometry
  SOURCES
    src/pose.cpp
    src/grid_mesh.cpp
    src/mesh_placement.cpp
    src/ray_triangle.cpp
    src/sphere_mesh.cpp
  PUBLIC_DEPS
    Eigen3::Eigen
)

ofa_add_test(geometry
  SOURCES
    tests/test_pose.cpp
    tests/test_grid_mesh.cpp
    tests/test_mesh_placement.cpp
    tests/test_ray_triangle.cpp
    tests/test_sphere_mesh.cpp
  DEPS
    ofa::geometry
)
