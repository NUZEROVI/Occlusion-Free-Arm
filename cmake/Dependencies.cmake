# Install locations are not set here; provide them through CMAKE_PREFIX_PATH.

find_package(Eigen3 3.4 REQUIRED NO_MODULE)

if(OFA_BUILD_GUI)
  find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)

  find_package(VTK REQUIRED COMPONENTS
    CommonCore
    CommonMath
    CommonDataModel
    FiltersCore
    FiltersSources
    IOPLY
    RenderingCore
    RenderingOpenGL2
    RenderingAnnotation
    RenderingFreeType
    InteractionStyle
    GUISupportQt
  )
endif()

if(OFA_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL      https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
    URL_HASH SHA256=63b9c77751a5b8f492486005f67533fdc58682b67476fcb91650be5958d5195a
  )
  FetchContent_MakeAvailable(googletest)

  include(GoogleTest)
endif()
