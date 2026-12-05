# Membrane state, grasp and release, and the geometric pull (later: PBD).
# Depends on geometry only.
ofa_add_library(sim
  SOURCES
    src/membrane.cpp
  PUBLIC_DEPS
    ofa::geometry
)

ofa_add_test(sim
  SOURCES
    tests/test_membrane.cpp
  DEPS
    ofa::sim
)
