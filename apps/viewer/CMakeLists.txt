# Qt + VTK desktop viewer. Wires the modules together; contains no physics
# or geometry decisions of its own.
add_executable(ofa_viewer
  main.cpp
  main_window.h
  main_window.cpp
)

# Run Qt's moc on headers that contain Q_OBJECT.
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
    VTK::InteractionStyle
    VTK::FiltersSources
)

ofa_set_warnings(ofa_viewer)

# VTK 9: register the implementation modules (e.g. the OpenGL2 backend for
# vtkRenderer) so that factory classes create working objects at runtime.
vtk_module_autoinit(
  TARGETS ofa_viewer
  MODULES ${VTK_LIBRARIES}
)
