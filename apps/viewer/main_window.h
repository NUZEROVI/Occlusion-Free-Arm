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

  // Display only: hides or shows the frustum lines. The observer camera
  // itself is unchanged, so later visibility results are not affected.
  void setFrustumVisible(bool visible);

  // The one definition of the observer camera. Drawing (now) and the
  // visibility computation (M3) both read it; VTK never redefines it.
  perception::ObserverCamera observerCamera_;

  vtkNew<vtkGenericOpenGLRenderWindow> renderWindow_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> frustumActor_;
};

}  // namespace ofa::viewer
