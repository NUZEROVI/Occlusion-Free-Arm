add_executable(ofa_viewer
  main.cpp
  main_window.h
  main_window.cpp
)

set_target_properties(ofa_viewer PROPERTIES AUTOMOC ON)

target_link_libraries(ofa_viewer
  PRIVATE
    ofa::geometry
    ofa::perception
    ofa::viz
    Qt6::Widgets
    VTK::GUISupportQt
    VTK::RenderingCore
    VTK::RenderingOpenGL2
    VTK::RenderingAnnotation
    VTK::RenderingFreeType
    VTK::InteractionStyle
    VTK::FiltersCore
    VTK::FiltersSources
)

ofa_set_warnings(ofa_viewer)

vtk_module_autoinit(
  TARGETS ofa_viewer
  MODULES ${VTK_LIBRARIES}
)
