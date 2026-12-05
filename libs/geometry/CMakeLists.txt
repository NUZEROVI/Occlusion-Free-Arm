# Poses, meshes, primitives, ray intersection. Depends on Eigen only.
ofa_add_library(geometry
  SOURCES
    src/pose.cpp
  PUBLIC_DEPS
    Eigen3::Eigen
)

ofa_add_test(geometry
  SOURCES
    tests/test_pose.cpp
  DEPS
    ofa::geometry
)
