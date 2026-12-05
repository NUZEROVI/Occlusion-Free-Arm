# Observer camera, frustum, target sampling, visibility ratio.
ofa_add_library(perception
  SOURCES
    src/observer_camera.cpp
    src/surface_samples.cpp
  PUBLIC_DEPS
    ofa::geometry
)

ofa_add_test(perception
  SOURCES
    tests/test_observer_camera.cpp
    tests/test_surface_samples.cpp
  DEPS
    ofa::perception
)
