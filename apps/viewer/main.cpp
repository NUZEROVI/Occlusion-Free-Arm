#include <QApplication>
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>

#include "main_window.h"

int main(int argc, char* argv[]) {
  // Must happen before QApplication exists: ask Qt for the OpenGL context
  // version and settings that VTK's renderer needs.
  QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());

  QApplication app(argc, argv);

  ofa::viewer::MainWindow window;
  window.resize(1280, 800);
  window.show();

  return app.exec();
}
