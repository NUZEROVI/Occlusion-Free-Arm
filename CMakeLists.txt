cmake_minimum_required(VERSION 3.24)

project(OcclusionFreeArm
  VERSION 0.1.0
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(OFA_BUILD_GUI   "Build the VTK adapters and the Qt viewer" ON)
option(OFA_BUILD_TESTS "Build the unit tests"                     ON)

include(cmake/Dependencies.cmake)
include(cmake/OfaTargets.cmake)

if(OFA_BUILD_TESTS)
  enable_testing()
endif()

message(STATUS "Eigen3 ${Eigen3_VERSION} | GUI ${OFA_BUILD_GUI} | tests ${OFA_BUILD_TESTS}")

# ---------------------------------------------------------------------------
# Modules. Order follows the dependency graph in docs/ARCHITECTURE.md.
# ---------------------------------------------------------------------------
add_subdirectory(libs/geometry)
add_subdirectory(libs/perception)

if(OFA_BUILD_GUI)
  add_subdirectory(libs/viz)
  add_subdirectory(apps/viewer)
endif()
