# Third-party libraries.
# Install locations are NOT written here; pass them through CMAKE_PREFIX_PATH
# (see CMakeUserPresets.json, which is not committed).

# --- Always needed: core modules depend on Eigen only ----------------------
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# --- GUI: VTK adapters (libs/viz) and the Qt viewer (apps/viewer) ----------
if(OFA_BUILD_GUI)
  find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)

  find_package(VTK REQUIRED COMPONENTS
    CommonCore
    CommonMath
    CommonDataModel
    FiltersSources
    RenderingCore
    RenderingOpenGL2
    RenderingAnnotation
    InteractionStyle
    GUISupportQt
  )
endif()

# --- Tests: GoogleTest, downloaded and built together with this project ----
if(OFA_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL      https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
    URL_HASH SHA256=63b9c77751a5b8f492486005f67533fdc58682b67476fcb91650be5958d5195a
  )
  FetchContent_MakeAvailable(googletest)

  include(GoogleTest)  # provides gtest_discover_tests()
endif()
