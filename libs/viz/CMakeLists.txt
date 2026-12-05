# VTK adapters. The only library that includes VTK headers.
ofa_add_library(viz
  SOURCES
    src/matrix_conversion.cpp
    src/frustum_wireframe.cpp
    src/mesh_conversion.cpp
    src/sight_lines.cpp
  PUBLIC_DEPS
    ofa::geometry
    VTK::CommonCore
    VTK::CommonMath
    VTK::CommonDataModel
)

ofa_add_test(viz
  SOURCES
    tests/test_matrix_conversion.cpp
    tests/test_frustum_wireframe.cpp
    tests/test_mesh_conversion.cpp
    tests/test_sight_lines.cpp
  DEPS
    ofa::viz
)
