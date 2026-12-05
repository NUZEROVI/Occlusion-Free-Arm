cmake_minimum_required(VERSION 3.24)

project(OcclusionFreeArm
  VERSION 0.1.0
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# Third-party libraries.
# Their install locations are NOT written here; pass them through
# CMAKE_PREFIX_PATH (see CMakeUserPresets.json, which is not committed).
# ---------------------------------------------------------------------------
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)

find_package(VTK REQUIRED COMPONENTS
  CommonCore
  FiltersSources
  RenderingCore
  RenderingOpenGL2
  RenderingAnnotation
  InteractionStyle
  GUISupportQt
)

# ---------------------------------------------------------------------------
# GoogleTest, downloaded and built together with this project.
# ---------------------------------------------------------------------------
include(FetchContent)
FetchContent_Declare(
  googletest
  URL      https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
  URL_HASH SHA256=63b9c77751a5b8f492486005f67533fdc58682b67476fcb91650be5958d5195a
)
FetchContent_MakeAvailable(googletest)

enable_testing()

message(STATUS "Eigen3 ${Eigen3_VERSION} | Qt ${Qt6_VERSION} | VTK ${VTK_VERSION}")
