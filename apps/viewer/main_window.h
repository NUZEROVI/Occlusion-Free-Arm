#pragma once

#include <array>

#include <QMainWindow>
#include <vtkActor.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkRenderer.h>

#include "ofa/geometry/triangle_mesh.h"
#include "ofa/perception/observer_camera.h"

class vtkProp;

namespace ofa::viewer {

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);

 private:
  // The same scene from four view cameras, one pane per quarter of the window.
  enum Pane { kOverview, kObserverView, kTopView, kSideView, kPaneCount };

  void setUpPanes();
  void addToAllPanes(vtkProp* prop);
  void addGroundGrid();
  void addWorldAxes();
  void addTarget();
  void addMembrane();
  void addObserverCamera();
  void createToolBar();
  void setFrustumVisible(bool visible);
  void resetViews();  // does not render

  // Single sources for both drawing and the visibility computation.
  perception::ObserverCamera observerCamera_;
  geometry::TriangleMesh membrane_;

  vtkNew<vtkGenericOpenGLRenderWindow> renderWindow_;
  std::array<vtkNew<vtkRenderer>, kPaneCount> panes_;
  vtkNew<vtkActor> frustumActor_;
};

}  // namespace ofa::viewer
