# Poses, meshes, primitives, ray intersection. Depends on Eigen only.
# Header-only for now; SOURCES are added when the first .cpp appears.
ofa_add_library(geometry
  PUBLIC_DEPS Eigen3::Eigen
)
