#include "main_window.h"

#include <QAction>
#include <QCheckBox>
#include <QLabel>
#include <QStatusBar>
#include <QToolBar>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkCornerAnnotation.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkMath.h>
#include <vtkPlaneSource.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSphereSource.h>
#include <vtkTextProperty.h>

#include "ofa/geometry/grid_mesh.h"
#include "ofa/geometry/pose.h"
#include "ofa/viz/frustum_wireframe.h"
#include "ofa/viz/matrix_conversion.h"
#include "ofa/viz/mesh_conversion.h"

namespace ofa::viewer {

namespace {

// Scene in W: metres, +Z up.
const Eigen::Vector3d kTargetCentre_W(-0.15, 0.45, 0.15);
constexpr double kTargetRadius = 0.15;
const Eigen::Vector3d kCameraEye_W(0.95, -0.55, 1.05);

// 0.7 m square, 6 cm above the target. Covers both the target's top-view
// footprint and its shadow on z = 0.36 as seen from the camera
// (x in [-0.10, 0.27], y in [0.06, 0.41]), with at least 6 cm to spare.
const Eigen::Vector3d kMembraneOrigin_W(-0.36, -0.02, 0.36);
constexpr double kMembraneSide = 0.7;
constexpr int kMembraneVerticesPerSide = 29;  // 2.5 cm spacing

struct PaneLayout {
  const char* title;
  double viewport[4];  // xmin, ymin, xmax, ymax as window fractions, origin bottom-left
  double shade;        // added to the background so neighbouring panes stand apart
};

// Indexed by MainWindow::Pane.
constexpr PaneLayout kPaneLayout[] = {
    {"Overview", {0.0, 0.5, 0.5, 1.0}, 0.0},
    {"Observer camera", {0.5, 0.5, 1.0, 1.0}, 0.035},
    {"Top", {0.0, 0.0, 0.5, 0.5}, 0.035},
    {"Side (looking along +Y)", {0.5, 0.0, 1.0, 0.5}, 0.0},
};

// What the free views frame at reset: the membrane, the target and the camera eye.
constexpr double kViewBounds[6] = {-0.4, 1.0, -0.6, 0.7, 0.0, 1.1};

void orbitFrom(vtkRenderer* pane, const Eigen::Vector3d& direction,
               const Eigen::Vector3d& viewUp) {
  vtkCamera* camera = pane->GetActiveCamera();
  camera->SetFocalPoint(0.0, 0.0, 0.0);
  camera->SetPosition(direction.normalized().data());
  camera->SetViewUp(viewUp.data());
  pane->ResetCamera(kViewBounds);   // keeps the direction
  pane->ResetCameraClippingRange();  // from all props, not just kViewBounds
}

// Puts the pane's view camera at the observer camera. Dragging in the pane
// moves only the view; the observer camera itself never moves.
void lookThrough(vtkRenderer* pane, const perception::ObserverCamera& observer) {
  const Eigen::Vector3d eye = observer.T_W_C.translation();
  const Eigen::Vector3d forward = observer.T_W_C.linear().col(2);  // +Z_C
  const Eigen::Vector3d down = observer.T_W_C.linear().col(1);     // +Y_C, image down
  // Focus at the target's depth so that dragging orbits around the target.
  const Eigen::Vector3d focus = eye + (kTargetCentre_W - eye).dot(forward) * forward;

  vtkCamera* camera = pane->GetActiveCamera();
  camera->SetPosition(eye.data());
  camera->SetFocalPoint(focus.data());
  camera->SetViewUp((-down).eval().data());
  // Both are vertical angles; the horizontal extent follows the pane's shape.
  camera->SetViewAngle(vtkMath::DegreesFromRadians(observer.verticalFovRad));
  pane->ResetCameraClippingRange();
}

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  setWindowTitle("Occlusion-Free Arm");

  auto* vtkWidget = new QVTKOpenGLNativeWidget(this);
  vtkWidget->setRenderWindow(renderWindow_);
  setCentralWidget(vtkWidget);

  setUpPanes();

  // Acts on whichever pane is under the mouse.
  vtkNew<vtkInteractorStyleTrackballCamera> style;
  renderWindow_->GetInteractor()->SetInteractorStyle(style);

  observerCamera_.T_W_C = geometry::lookAt(kCameraEye_W, kTargetCentre_W);
  observerCamera_.verticalFovRad = 0.5;
  observerCamera_.aspect = 4.0 / 3.0;
  observerCamera_.nearDist = 0.1;
  observerCamera_.farDist = 2.0;

  addGroundGrid();
  addWorldAxes();
  addTarget();
  addMembrane();
  addObserverCamera();
  createToolBar();
  resetViews();

  // A label rather than showMessage(): toolbar hover tips clear temporary messages.
  statusBar()->addWidget(new QLabel(
      "red X, green Y, blue Z  |  axes at origin = world W, "
      "axes in the air + frustum = observer camera C, translucent sheet = membrane  |  "
      "drag in a pane to rotate that view, wheel: zoom",
      this));
}

void MainWindow::setUpPanes() {
  static_assert(std::size(kPaneLayout) == kPaneCount);
  for (int i = 0; i < kPaneCount; ++i) {
    const PaneLayout& layout = kPaneLayout[i];
    vtkRenderer* pane = panes_[i];
    const double* v = layout.viewport;
    pane->SetViewport(v[0], v[1], v[2], v[3]);
    pane->SetBackground(0.10 + layout.shade, 0.11 + layout.shade, 0.14 + layout.shade);
    renderWindow_->AddRenderer(pane);

    vtkNew<vtkCornerAnnotation> title;
    title->SetText(vtkCornerAnnotation::UpperLeft, layout.title);
    title->SetMaximumFontSize(15);
    title->GetTextProperty()->SetColor(0.85, 0.86, 0.92);
    pane->AddViewProp(title);
  }
}

void MainWindow::addToAllPanes(vtkProp* prop) {
  for (auto& pane : panes_) {
    pane->AddViewProp(prop);
  }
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
  addToAllPanes(actor);
}

void MainWindow::addWorldAxes() {
  vtkNew<vtkAxesActor> axes;
  axes->SetTotalLength(0.3, 0.3, 0.3);
  axes->AxisLabelsOff();
  addToAllPanes(axes);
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
  actor->GetProperty()->SetColor(0.85, 0.25, 0.25);
  addToAllPanes(actor);
}

void MainWindow::addMembrane() {
  geometry::GridSpec spec;
  spec.origin = kMembraneOrigin_W;
  spec.sideU = Eigen::Vector3d(kMembraneSide, 0.0, 0.0);
  spec.sideV = Eigen::Vector3d(0.0, kMembraneSide, 0.0);
  spec.countU = kMembraneVerticesPerSide;
  spec.countV = kMembraneVerticesPerSide;
  membrane_ = geometry::makeGridMesh(spec);

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(viz::toPolyData(membrane_));

  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  vtkProperty* property = actor->GetProperty();
  property->SetColor(0.56, 0.50, 0.86);
  property->SetOpacity(0.6);
  property->EdgeVisibilityOn();
  property->SetEdgeColor(0.42, 0.37, 0.72);
  addToAllPanes(actor);
}

void MainWindow::addObserverCamera() {
  vtkNew<vtkAxesActor> axes;
  axes->SetTotalLength(0.2, 0.2, 0.2);
  axes->AxisLabelsOff();
  axes->SetUserMatrix(viz::toVtkMatrix(observerCamera_.T_W_C));
  // Left out of the observer's own pane: the axes sit at its eye and would cover the image.
  for (int i = 0; i < kPaneCount; ++i) {
    if (i != kObserverView) {
      panes_[i]->AddViewProp(axes);
    }
  }

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(viz::makeFrustumWireframe(
      observerCamera_.T_W_C.translation(),
      perception::frustumCornersWorld(observerCamera_)));

  frustumActor_->SetMapper(mapper);
  frustumActor_->GetProperty()->SetColor(0.75, 0.78, 0.88);
  frustumActor_->GetProperty()->SetLineWidth(1.5);
  frustumActor_->GetProperty()->LightingOff();
  addToAllPanes(frustumActor_);
}

void MainWindow::createToolBar() {
  QToolBar* toolBar = addToolBar("View");
  toolBar->setMovable(false);

  QAction* reset = toolBar->addAction("Reset views");
  reset->setToolTip("Put every pane back to its starting view");
  connect(reset, &QAction::triggered, this, [this] {
    resetViews();
    renderWindow_->Render();
  });
  toolBar->addSeparator();

  auto* frustumBox = new QCheckBox("Show frustum", toolBar);
  frustumBox->setChecked(true);
  frustumBox->setToolTip("Show or hide the observer camera's viewing frustum");
  toolBar->addWidget(frustumBox);

  connect(frustumBox, &QCheckBox::toggled, this, &MainWindow::setFrustumVisible);
}

void MainWindow::setFrustumVisible(bool visible) {
  frustumActor_->SetVisibility(visible);
  renderWindow_->Render();  // VTK does not redraw on property changes
}

// Moves only the VTK view cameras; the observer camera never follows them.
void MainWindow::resetViews() {
  // azimuth 20 deg, elevation 22 deg
  orbitFrom(panes_[kOverview], Eigen::Vector3d(0.871, 0.317, 0.375), Eigen::Vector3d::UnitZ());
  lookThrough(panes_[kObserverView], observerCamera_);
  orbitFrom(panes_[kTopView], Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitY());
  orbitFrom(panes_[kSideView], -Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ());
}

}  // namespace ofa::viewer
