# VTK adapters: turn geometry types into VTK objects. The only library
# module allowed to include VTK headers.
ofa_add_library(viz
  SOURCES
    src/matrix_conversion.cpp
    src/frustum_wireframe.cpp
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
  DEPS
    ofa::viz
)
