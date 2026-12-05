#include <QApplication>
#include <QCommandLineParser>
#include <QSurfaceFormat>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>

#include "main_window.h"

int main(int argc, char* argv[]) {
  // Must be set before QApplication is constructed.
  QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());

  QApplication app(argc, argv);

  QCommandLineParser parser;
  parser.setApplicationDescription("Occlusion-Free Arm viewer");
  parser.addHelpOption();
  const QCommandLineOption recordOption(
      "record",
      "Play the scripted demo, save each frame of the observer camera pane as a PNG in <dir>, "
      "then quit.",
      "dir");
  parser.addOption(recordOption);
  parser.process(app);

  ofa::viewer::MainWindow window;
  window.resize(1280, 800);
  window.show();

  if (parser.isSet(recordOption)) {
    const QString dir = parser.value(recordOption);
    // From inside the event loop, once the window is on screen.
    QTimer::singleShot(0, &window,
                       [&app, &window, dir] { app.exit(window.recordDemo(dir) ? 0 : 1); });
  }
  return app.exec();
}
