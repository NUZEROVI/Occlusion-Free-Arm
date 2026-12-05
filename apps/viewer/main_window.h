#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>
#include <QMainWindow>
#include <vtkActor.h>
#include <vtkCornerAnnotation.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkLookupTable.h>
#include <vtkNew.h>
#include <vtkPolyDataMapper.h>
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
  void setUpVisibility();
  void createToolBar();
  void setFrustumVisible(bool visible);
  void setSightLinesVisible(bool visible);
  void updateVisibility();  // does not render
  void resetViews();        // does not render

  // Single sources for both drawing and the visibility computation.
  perception::ObserverCamera observerCamera_;
  geometry::TriangleMesh target_;
  geometry::TriangleMesh membrane_;
  // Fixed while the observer camera and the target stay where they are.
  std::vector<Eigen::Vector3d> referencePoints_;

  vtkNew<vtkGenericOpenGLRenderWindow> renderWindow_;
  std::array<vtkNew<vtkRenderer>, kPaneCount> panes_;
  vtkNew<vtkActor> frustumActor_;
  vtkNew<vtkActor> targetActor_;
  vtkNew<vtkLookupTable> ratioColours_;  // visible ratio 0..1 to red..green
  vtkNew<vtkCornerAnnotation> ratioText_;
  vtkNew<vtkPolyDataMapper> sightLinesMapper_;
  vtkNew<vtkActor> sightLinesActor_;
};

}  // namespace ofa::viewer
