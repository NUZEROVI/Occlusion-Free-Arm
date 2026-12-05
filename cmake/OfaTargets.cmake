# Helper functions so that every module is declared the same way.
#
#   libs/<name>/
#     include/ofa/<name>/   public headers
#     src/                  implementation (optional: omit for header-only)
#     tests/                unit tests

# Compiler warnings for our own code (not applied to third-party targets).
function(ofa_set_warnings target)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

# ofa_add_library(<name>
#   [SOURCES      <files>...]     # omit for a header-only module
#   [PUBLIC_DEPS  <targets>...]   # needed by our public headers -> passed on
#   [PRIVATE_DEPS <targets>...])  # needed only inside src/
#
# Creates target ofa_<name> and the alias ofa::<name>.
function(ofa_add_library name)
  cmake_parse_arguments(ARG "" "" "SOURCES;PUBLIC_DEPS;PRIVATE_DEPS" ${ARGN})
  set(target ofa_${name})

  if(ARG_SOURCES)
    add_library(${target} STATIC ${ARG_SOURCES})
    target_include_directories(${target} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(${target}
      PUBLIC  ${ARG_PUBLIC_DEPS}
      PRIVATE ${ARG_PRIVATE_DEPS}
    )
    ofa_set_warnings(${target})
  else()
    # Header-only: nothing to compile, only usage requirements to pass on.
    add_library(${target} INTERFACE)
    target_include_directories(${target} INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(${target} INTERFACE ${ARG_PUBLIC_DEPS})
  endif()

  add_library(ofa::${name} ALIAS ${target})
endfunction()

# ofa_add_test(<name>
#   SOURCES <files>...
#   DEPS    <targets>...)
#
# Creates test executable ofa_<name>_tests and registers every TEST() with CTest.
function(ofa_add_test name)
  if(NOT OFA_BUILD_TESTS)
    return()
  endif()

  cmake_parse_arguments(ARG "" "" "SOURCES;DEPS" ${ARGN})
  set(target ofa_${name}_tests)

  add_executable(${target} ${ARG_SOURCES})
  target_link_libraries(${target} PRIVATE ${ARG_DEPS} GTest::gtest_main)
  ofa_set_warnings(${target})
  gtest_discover_tests(${target})
endfunction()
