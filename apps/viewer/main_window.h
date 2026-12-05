#pragma once

#include <QMainWindow>
#include <vtkActor.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkRenderer.h>

#include "ofa/perception/observer_camera.h"

namespace ofa::viewer {

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);

 private:
  void addGroundGrid();
  void addWorldAxes();
  void addTarget();
  void addObserverCamera();
  void setInitialView();
  void createToolBar();
  void setFrustumVisible(bool visible);

  // Single source for both drawing and the visibility computation.
  perception::ObserverCamera observerCamera_;

  vtkNew<vtkGenericOpenGLRenderWindow> renderWindow_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> frustumActor_;
};

}  // namespace ofa::viewer
