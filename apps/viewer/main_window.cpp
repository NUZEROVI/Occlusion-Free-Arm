#include "main_window.h"

#include <QCheckBox>
#include <QStatusBar>
#include <QToolBar>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkPlaneSource.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSphereSource.h>

#include "ofa/geometry/pose.h"
#include "ofa/viz/frustum_wireframe.h"
#include "ofa/viz/matrix_conversion.h"

namespace ofa::viewer {

namespace {

// M0 scene in world frame W (metres, +Z up). Same numbers as the notes figure.
const Eigen::Vector3d kTargetCentre_W(-0.15, 0.45, 0.15);
constexpr double kTargetRadius = 0.15;
const Eigen::Vector3d kCameraEye_W(0.95, -0.55, 1.05);

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  setWindowTitle("Occlusion-Free Arm");

  // Qt side: the widget that hosts VTK's OpenGL drawing.
  auto* vtkWidget = new QVTKOpenGLNativeWidget(this);  // owned by this window
  vtkWidget->setRenderWindow(renderWindow_);
  setCentralWidget(vtkWidget);

  // VTK side: render window -> renderer -> actors.
  renderWindow_->AddRenderer(renderer_);
  renderer_->SetBackground(0.10, 0.11, 0.14);

  vtkNew<vtkInteractorStyleTrackballCamera> style;  // left drag rotates the VIEW
  renderWindow_->GetInteractor()->SetInteractorStyle(style);

  // The observer camera: placed with lookAt, aimed at the target.
  observerCamera_.T_W_C = geometry::lookAt(kCameraEye_W, kTargetCentre_W);
  observerCamera_.verticalFovRad = 0.5;
  observerCamera_.aspect = 4.0 / 3.0;
  observerCamera_.nearDist = 0.1;
  observerCamera_.farDist = 2.0;

  addGroundGrid();
  addWorldAxes();
  addTarget();
  addObserverCamera();
  setInitialView();
  createToolBar();

  statusBar()->showMessage(
      "M0 scene  |  red X, green Y, blue Z  |  axes at origin = world W, "
      "axes in the air + frustum = observer camera C  |  "
      "left-drag: rotate view, wheel: zoom");
}

void MainWindow::addGroundGrid() {
  vtkNew<vtkPlaneSource> plane;  // 2 m x 2 m at z = 0, 10 cm cells
  plane->SetOrigin(-1.0, -1.0, 0.0);
  plane->SetPoint1(1.0, -1.0, 0.0);
  plane->SetPoint2(-1.0, 1.0, 0.0);
  plane->SetResolution(20, 20);

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputConnection(plane->GetOutputPort());

  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  actor->GetProperty()->SetRepresentationToWireframe();
  actor->GetProperty()->SetColor(0.30, 0.32, 0.38);
  actor->GetProperty()->LightingOff();
  renderer_->AddActor(actor);
}

void MainWindow::addWorldAxes() {
  vtkNew<vtkAxesActor> axes;  // red X, green Y, blue Z at the origin of W
  axes->SetTotalLength(0.3, 0.3, 0.3);
  axes->AxisLabelsOff();
  renderer_->AddActor(axes);
}

void MainWindow::addTarget() {
  vtkNew<vtkSphereSource> sphere;
  sphere->SetCenter(kTargetCentre_W.data());
  sphere->SetRadius(kTargetRadius);
  sphere->SetThetaResolution(48);
  sphere->SetPhiResolution(32);

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputConnection(sphere->GetOutputPort());

  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  actor->GetProperty()->SetColor(0.85, 0.25, 0.25);  // red: not visible yet
  renderer_->AddActor(actor);
}

void MainWindow::addObserverCamera() {
  // Axes of C. The actor itself sits at the origin; its user matrix T_W_C
  // moves it, exactly like p_W = T_W_C * p_C.
  vtkNew<vtkAxesActor> axes;
  axes->SetTotalLength(0.2, 0.2, 0.2);
  axes->AxisLabelsOff();
  axes->SetUserMatrix(viz::toVtkMatrix(observerCamera_.T_W_C));
  renderer_->AddActor(axes);

  // Frustum: corners come from perception, VTK only draws the lines.
  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(viz::makeFrustumWireframe(
      observerCamera_.T_W_C.translation(),
      perception::frustumCornersWorld(observerCamera_)));

  frustumActor_->SetMapper(mapper);
  frustumActor_->GetProperty()->SetColor(0.75, 0.78, 0.88);
  frustumActor_->GetProperty()->SetLineWidth(1.5);
  frustumActor_->GetProperty()->LightingOff();
  renderer_->AddActor(frustumActor_);
}

void MainWindow::createToolBar() {
  QToolBar* toolBar = addToolBar("View");
  toolBar->setMovable(false);

  auto* frustumBox = new QCheckBox("Show frustum", toolBar);  // owned by the toolbar
  frustumBox->setChecked(true);
  frustumBox->setToolTip("Show or hide the observer camera's viewing frustum");
  toolBar->addWidget(frustumBox);

  connect(frustumBox, &QCheckBox::toggled, this, &MainWindow::setFrustumVisible);
}

void MainWindow::setFrustumVisible(bool visible) {
  frustumActor_->SetVisibility(visible);
  renderWindow_->Render();  // VTK redraws only when asked
}

void MainWindow::setInitialView() {
  // VTK's view camera: where YOU look from. Unrelated to the observer camera.
  vtkCamera* view = renderer_->GetActiveCamera();
  view->SetFocalPoint(0.0, 0.2, 0.3);
  view->SetPosition(0.0 + 3.0 * 0.871, 0.2 + 3.0 * 0.317, 0.3 + 3.0 * 0.375);
  view->SetViewUp(0.0, 0.0, 1.0);
  renderer_->ResetCamera();  // keep the direction, fit everything in view
}

}  // namespace ofa::viewer
