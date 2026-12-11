#include "main_window.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <Eigen/Geometry>
#include <QAction>
#include <QCheckBox>
#include <QDir>
#include <QImage>
#include <QKeyEvent>
#include <QLabel>
#include <QRect>
#include <QStatusBar>
#include <QToolBar>
#include <QtGlobal>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkMath.h>
#include <vtkPlaneSource.h>
#include <vtkPolyDataNormals.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkTextProperty.h>

#include "ofa/geometry/grid_mesh.h"
#include "ofa/geometry/mesh_placement.h"
#include "ofa/geometry/pose.h"
#include "ofa/geometry/sphere_mesh.h"
#include "ofa/perception/surface_samples.h"
#include "ofa/perception/visibility.h"
#include "ofa/viz/frustum_wireframe.h"
#include "ofa/viz/gripper_shape.h"
#include "ofa/viz/matrix_conversion.h"
#include "ofa/viz/mesh_conversion.h"
#include "ofa/viz/mesh_io.h"
#include "ofa/viz/sight_lines.h"

namespace ofa::viewer {

namespace {

// Scene in W: metres, +Z up. The target fills a 0.3 m tall box centred here,
// standing on the ground.
const Eigen::Vector3d kTargetCentre_W(-0.15, 0.45, 0.15);
constexpr double kTargetRadius = 0.15;

// Stanford Bunny, written by scripts/fetch_bunny.sh. In the file +Y is up and
// the nose points along -X. Once stood on +Z, a 90 degree turn about +Z points
// the nose along -Y, so the observer camera sees the face and both ears.
constexpr char kBunnyPath[] = OFA_DATA_DIR "/bun_zipper.ply";
constexpr double kBunnyYawDeg = 90.0;

// Shown instead when the bunny file is missing.
constexpr int kTargetRings = 32;
constexpr int kTargetSegments = 48;
const Eigen::Vector3d kCameraEye_W(0.95, -0.55, 1.05);

// 0.7 m square, 6 cm above the target. Covers both the target's top-view
// footprint and its shadow on z = 0.36 as seen from the camera, with at least
// 4.5 cm to spare. Shadows: bunny x in [-0.15, 0.29], y in [0.04, 0.37];
// sphere x in [-0.10, 0.27], y in [0.06, 0.41].
const Eigen::Vector3d kMembraneOrigin_W(-0.36, -0.02, 0.36);
constexpr double kMembraneSide = 0.7;
constexpr int kMembraneVerticesPerSide = 29;  // 2.5 cm spacing

// Gripper: viz::GripperShape's defaults, fingers 4 cm apart when open.
constexpr double kOpenGap = 0.04;
constexpr double kClosedGap = 0.004;
constexpr double kGraspRadius = 0.03;   // membrane vertices this close to the TCP get grasped
constexpr double kGripperSpeed = 0.15;  // m/s while a move key is held
constexpr int kStepIntervalMs = 15;  // asks for about 60 steps a second; drawing sets the real rate
constexpr double kLongestStepS = 0.1;  // after a stall, move as if one slow frame passed
// Green while Space would grasp something, or while holding.
constexpr double kInReachColour[3] = {0.45, 0.85, 0.45};
constexpr double kOutOfReachColour[3] = {0.82, 0.83, 0.88};
// The side view looks at the TCP from this far; about 0.3 m of height shows.
constexpr double kSideViewDistance = 0.6;

// The scripted demo for --record. Each step moves the gripper along
// `direction_W` (zero to wait) at kGripperSpeed; where marked, Space is
// pressed at the start of the step. The gripper leaves the observer camera's
// view while pulling, so a release would not show.
struct DemoStep {
  Eigen::Vector3d direction_W;
  double seconds;
  bool pressSpaceFirst;
};
const DemoStep kDemo[] = {
    {Eigen::Vector3d::Zero(), 0.8, false},          // out of reach
    {-Eigen::Vector3d::UnitZ(), 0.9, false},        // down to the membrane's free edge
    {Eigen::Vector3d::Zero(), 0.6, false},          // in reach
    {Eigen::Vector3d::Zero(), 0.6, true},           // grasp
    {Eigen::Vector3d(-1.0, 0.0, 1.0), 3.0, false},  // pull back and up
    {Eigen::Vector3d::Zero(), 2.0, false},          // the result, before the GIF loops
};
constexpr double kDemoFps = 12.5;  // 80 ms a frame: GIF delays are whole centiseconds
// Saved frame widths in pixels.
constexpr int kObserverFrameWidth = 640;
constexpr int kAllPanesFrameWidth = 960;

// Above the middle of the membrane's free edge.
const Eigen::Vector3d kGripperStart_W(0.34, 0.33, 0.50);

// Points spread over the target; about 40 % of them end up as reference points.
constexpr int kTargetSamples = 2000;
constexpr unsigned kSampleSeed = 1;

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
    {"Side, follows the gripper (looking along +Y)", {0.5, 0.0, 1.0, 0.5}, 0.0},
};

// What the free views frame at reset: the membrane, the target and the camera eye.
constexpr double kViewBounds[6] = {-0.4, 1.0, -0.6, 0.7, 0.0, 1.1};

geometry::TriangleMesh membraneSheet() {
  geometry::GridSpec spec;
  spec.origin = kMembraneOrigin_W;
  spec.sideU = Eigen::Vector3d(kMembraneSide, 0.0, 0.0);
  spec.sideV = Eigen::Vector3d(0.0, kMembraneSide, 0.0);
  spec.countU = kMembraneVerticesPerSide;
  spec.countV = kMembraneVerticesPerSide;
  return geometry::makeGridMesh(spec);
}

// The edge at x = -0.36, on the far side from the observer camera.
std::vector<int> membranePinnedEdge() {
  std::vector<int> pinned;
  for (int j = 0; j < kMembraneVerticesPerSide; ++j) {
    pinned.push_back(geometry::gridIndex(0, j, kMembraneVerticesPerSide));
  }
  return pinned;
}

// +Z_G (the fingers) along -Z_W, the fingers opening along X_W.
geometry::Pose fingersDownAt(const Eigen::Vector3d& tcp_W) {
  geometry::Pose T_W_G = geometry::Pose::Identity();
  T_W_G.linear() = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
  T_W_G.translation() = tcp_W;
  return T_W_G;
}

// Direction in W for a move key, zero for any other key.
Eigen::Vector3d moveDirection(int key) {
  switch (key) {
    case Qt::Key_Left:
      return -Eigen::Vector3d::UnitX();
    case Qt::Key_Right:
      return Eigen::Vector3d::UnitX();
    case Qt::Key_Down:
      return -Eigen::Vector3d::UnitY();
    case Qt::Key_Up:
      return Eigen::Vector3d::UnitY();
    case Qt::Key_PageDown:
      return -Eigen::Vector3d::UnitZ();
    case Qt::Key_PageUp:
      return Eigen::Vector3d::UnitZ();
    default:
      return Eigen::Vector3d::Zero();
  }
}

void orbitFrom(vtkRenderer* pane, const Eigen::Vector3d& direction_W,
               const Eigen::Vector3d& viewUp_W) {
  vtkCamera* camera = pane->GetActiveCamera();
  camera->SetFocalPoint(0.0, 0.0, 0.0);
  camera->SetPosition(direction_W.normalized().data());
  camera->SetViewUp(viewUp_W.data());
  pane->ResetCamera(kViewBounds);   // keeps the direction
  pane->ResetCameraClippingRange();  // from all props, not just kViewBounds
}

// Looks along +Y at `focus_W`, Z up.
void lookAlongYAt(vtkRenderer* pane, const Eigen::Vector3d& focus_W) {
  vtkCamera* camera = pane->GetActiveCamera();
  camera->SetFocalPoint(focus_W.data());
  camera->SetPosition((focus_W - kSideViewDistance * Eigen::Vector3d::UnitY()).eval().data());
  camera->SetViewUp(0.0, 0.0, 1.0);
  pane->ResetCameraClippingRange();
}

// Moves the pane's camera by `by_W`, keeping its direction and zoom.
void shiftCamera(vtkRenderer* pane, const Eigen::Vector3d& by_W) {
  vtkCamera* camera = pane->GetActiveCamera();
  Eigen::Vector3d position_W;
  Eigen::Vector3d focus_W;
  camera->GetPosition(position_W.data());
  camera->GetFocalPoint(focus_W.data());
  camera->SetPosition((position_W + by_W).eval().data());
  camera->SetFocalPoint((focus_W + by_W).eval().data());
}

// Puts the pane's view camera at the observer camera. Dragging in the pane
// moves only the view; the observer camera itself never moves.
void lookThrough(vtkRenderer* pane, const perception::ObserverCamera& observer) {
  const Eigen::Vector3d eye_W = observer.T_W_C.translation();
  const Eigen::Vector3d zC_W = observer.T_W_C.linear().col(2);
  const Eigen::Vector3d yC_W = observer.T_W_C.linear().col(1);  // image down
  // Focus at the target's depth so that dragging orbits around the target.
  const Eigen::Vector3d focus_W = eye_W + (kTargetCentre_W - eye_W).dot(zC_W) * zC_W;

  vtkCamera* camera = pane->GetActiveCamera();
  camera->SetPosition(eye_W.data());
  camera->SetFocalPoint(focus_W.data());
  camera->SetViewUp((-yC_W).eval().data());
  // Both are vertical angles; the horizontal extent follows the pane's shape.
  camera->SetViewAngle(vtkMath::DegreesFromRadians(observer.verticalFovRad));
  pane->ResetCameraClippingRange();
}

}  // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), membrane_(membraneSheet(), membranePinnedEdge()) {
  setWindowTitle("Occlusion-Free Arm");

  auto* vtkWidget = new QVTKOpenGLNativeWidget(this);
  vtkWidget->setRenderWindow(renderWindow_);
  setCentralWidget(vtkWidget);
  vtkWidget->installEventFilter(this);
  vtkWidget->setFocus();  // the gripper keys work without clicking first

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
  addGripper();
  addObserverCamera();
  setUpVisibility();
  createToolBar();
  updateVisibility();
  resetViews();

  gripperTimer_.setInterval(kStepIntervalMs);
  connect(&gripperTimer_, &QTimer::timeout, this, &MainWindow::stepGripper);

  // A label rather than showMessage(): toolbar hover tips clear temporary messages.
  statusBar()->addWidget(new QLabel(
      "red X, green Y, blue Z  |  axes at origin: world W, axes in the air + frustum: "
      "observer camera C  |  target red: hidden, green: visible  |  "
      "drag: rotate a pane, wheel: zoom",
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
  if (const auto bunny = viz::readPlyMesh(kBunnyPath)) {
    // O is the frame the PLY file is written in.
    const Eigen::Matrix3d R_W_O =
        (Eigen::AngleAxisd(vtkMath::RadiansFromDegrees(kBunnyYawDeg), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(vtkMath::Pi() / 2, Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    const Eigen::Vector3d base_W = kTargetCentre_W - kTargetRadius * Eigen::Vector3d::UnitZ();
    target_ = geometry::placeUpright(*bunny, R_W_O, 2.0 * kTargetRadius, base_W);
  } else {
    qWarning("Cannot read %s, so the target is a sphere. Run scripts/fetch_bunny.sh.", kBunnyPath);
    target_ =
        geometry::makeSphereMesh(kTargetCentre_W, kTargetRadius, kTargetRings, kTargetSegments);
  }

  // Shared vertex normals for smooth shading. Only the drawing changes; the
  // visibility computation keeps using target_.
  vtkNew<vtkPolyDataNormals> normals;
  normals->SetInputData(viz::toPolyData(target_));
  normals->SetSplitting(false);    // smooth everywhere, no hard edges to keep
  normals->SetConsistency(false);  // the winding is already consistent

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputConnection(normals->GetOutputPort());
  targetActor_->SetMapper(mapper);
  addToAllPanes(targetActor_);
}

void MainWindow::addMembrane() {
  membranePolyData_ = viz::toPolyData(membrane_.mesh());

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(membranePolyData_);

  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  vtkProperty* property = actor->GetProperty();
  property->SetColor(0.56, 0.50, 0.86);
  property->SetOpacity(0.6);
  property->EdgeVisibilityOn();
  property->SetEdgeColor(0.42, 0.37, 0.72);
  addToAllPanes(actor);
}

void MainWindow::addGripper() {
  T_W_G_ = fingersDownAt(kGripperStart_W);

  gripperMapper_->SetInputData(viz::makeGripper(viz::GripperShape{}, kOpenGap));
  gripperActor_->SetMapper(gripperMapper_);
  gripperActor_->SetUserMatrix(viz::toVtkMatrix(T_W_G_));
  addToAllPanes(gripperActor_);

  gripperText_->SetMaximumFontSize(16);
  gripperText_->GetTextProperty()->SetColor(0.95, 0.95, 0.98);
  panes_[kSideView]->AddViewProp(gripperText_);
  updateGripperHint();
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

void MainWindow::setUpVisibility() {
  referencePoints_W_ = perception::selectReferencePoints(
      observerCamera_, target_, perception::sampleSurface(target_, kTargetSamples, kSampleSeed));

  ratioColours_->SetHueRange(0.0, 1.0 / 3.0);  // red at 0, green at 1
  ratioColours_->SetSaturationRange(0.7, 0.7);
  ratioColours_->SetValueRange(0.85, 0.85);
  ratioColours_->SetTableRange(0.0, 1.0);
  ratioColours_->Build();

  ratioText_->SetMaximumFontSize(20);
  ratioText_->GetTextProperty()->SetColor(0.95, 0.95, 0.98);
  ratioText_->GetTextProperty()->BoldOn();
  panes_[kObserverView]->AddViewProp(ratioText_);

  // Cell scalar "clear": 0 blocked, 1 clear.
  vtkNew<vtkLookupTable> clearColours;
  clearColours->SetNumberOfTableValues(2);
  clearColours->SetTableValue(0, 0.95, 0.35, 0.35);
  clearColours->SetTableValue(1, 0.40, 0.90, 0.50);
  clearColours->SetTableRange(0.0, 1.0);
  sightLinesMapper_->SetLookupTable(clearColours);
  sightLinesMapper_->SetScalarModeToUseCellData();
  // Unsigned char scalars would otherwise be taken as colours themselves.
  sightLinesMapper_->SetColorModeToMapScalars();
  sightLinesMapper_->SetScalarRange(0.0, 1.0);

  sightLinesActor_->SetMapper(sightLinesMapper_);
  vtkProperty* property = sightLinesActor_->GetProperty();
  property->SetPointSize(5.0);
  property->SetRenderPointsAsSpheres(true);
  property->SetOpacity(0.6);
  property->LightingOff();
  sightLinesActor_->SetVisibility(false);
  addToAllPanes(sightLinesActor_);
}

void MainWindow::updateVisibility() {
  const perception::Visibility visibility =
      perception::measureVisibility(observerCamera_, referencePoints_W_, {&membrane_.mesh()});

  double rgb[3];
  ratioColours_->GetColor(visibility.ratio(), rgb);
  targetActor_->GetProperty()->SetColor(rgb);

  char text[96];
  std::snprintf(text, sizeof text, "Visible %.1f %%  (%d of %zu points)",
                100.0 * visibility.ratio(), visibility.clearCount, referencePoints_W_.size());
  ratioText_->SetText(vtkCornerAnnotation::LowerLeft, text);

  sightLinesMapper_->SetInputData(viz::makeSightLines(observerCamera_.T_W_C.translation(),
                                                      referencePoints_W_, visibility.clear));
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

  // The check boxes take no keyboard focus, so Space keeps grasping instead of
  // ticking the box last clicked.
  auto* frustumBox = new QCheckBox("Show frustum", toolBar);
  frustumBox->setChecked(true);
  frustumBox->setFocusPolicy(Qt::NoFocus);
  frustumBox->setToolTip("Show or hide the observer camera's viewing frustum");
  toolBar->addWidget(frustumBox);
  connect(frustumBox, &QCheckBox::toggled, this, &MainWindow::setFrustumVisible);

  auto* sightLinesBox = new QCheckBox("Show sight lines", toolBar);
  sightLinesBox->setToolTip(
      "Lines from the observer camera to the target points it would see without the "
      "membrane: green clear, red blocked");
  sightLinesBox->setFocusPolicy(Qt::NoFocus);
  toolBar->addWidget(sightLinesBox);
  connect(sightLinesBox, &QCheckBox::toggled, this, &MainWindow::setSightLinesVisible);
  toolBar->addSeparator();

  toolBar->addWidget(
      new QLabel("Gripper: arrow keys and PgUp/PgDn move it, Space grasps or releases; "
                 "green: in reach",
                 toolBar));
}

void MainWindow::setFrustumVisible(bool visible) {
  frustumActor_->SetVisibility(visible);
  renderWindow_->Render();  // VTK does not redraw on property changes
}

void MainWindow::setSightLinesVisible(bool visible) {
  sightLinesActor_->SetVisibility(visible);
  renderWindow_->Render();
}

// Moves only the VTK view cameras; the observer camera never follows them.
void MainWindow::resetViews() {
  // azimuth 20 deg, elevation 22 deg
  orbitFrom(panes_[kOverview], Eigen::Vector3d(0.871, 0.317, 0.375), Eigen::Vector3d::UnitZ());
  lookThrough(panes_[kObserverView], observerCamera_);
  orbitFrom(panes_[kTopView], Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitY());
  lookAlongYAt(panes_[kSideView], T_W_G_.translation());
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
  const QEvent::Type type = event->type();
  if (type == QEvent::FocusOut) {
    heldKeys_.clear();  // a release while unfocused would never arrive
  } else if (type == QEvent::KeyPress || type == QEvent::KeyRelease) {
    const auto* keyEvent = static_cast<QKeyEvent*>(event);
    const int key = keyEvent->key();
    const bool isMoveKey = !moveDirection(key).isZero();
    if (!isMoveKey && key != Qt::Key_Space) {
      return QMainWindow::eventFilter(watched, event);
    }
    // Held keys repeat; only the first press and the real release count.
    if (!keyEvent->isAutoRepeat()) {
      if (type == QEvent::KeyRelease) {
        heldKeys_.remove(key);
      } else if (isMoveKey) {
        heldKeys_.insert(key);
        if (!gripperTimer_.isActive()) {
          sinceLastStep_.start();
          gripperTimer_.start();
        }
      } else {
        toggleGrasp();
      }
    }
    return true;  // handled here; VTK does not see it
  }
  return QMainWindow::eventFilter(watched, event);
}

void MainWindow::updateGripperHint() {
  const Eigen::Vector3d tcp_W = T_W_G_.translation();
  const double nearest = membrane_.distanceToNearestFree(tcp_W);
  const bool inReach = nearest <= kGraspRadius;
  const double* rgb = inReach ? kInReachColour : kOutOfReachColour;
  gripperActor_->GetProperty()->SetColor(rgb[0], rgb[1], rgb[2]);

  const char* action = membrane_.isGrasped() ? "Space releases"
                       : inReach             ? "Space grasps"
                                             : "out of reach";
  char text[128];
  std::snprintf(text, sizeof text, "TCP (%.2f, %.2f, %.2f) m\nnearest unpinned vertex %.1f cm: %s",
                tcp_W.x(), tcp_W.y(), tcp_W.z(), 100.0 * nearest, action);
  gripperText_->SetText(vtkCornerAnnotation::LowerLeft, text);
}

void MainWindow::toggleGrasp() {
  if (membrane_.isGrasped()) {
    membrane_.release();
  } else if (membrane_.grasp(T_W_G_, kGraspRadius) == 0) {
    const QString why =
        QString("no membrane vertex within %1 cm of the TCP").arg(100.0 * kGraspRadius);
    statusBar()->showMessage("Nothing to grasp: " + why, 3000);
    return;
  }
  gripperMapper_->SetInputData(
      viz::makeGripper(viz::GripperShape{}, membrane_.isGrasped() ? kClosedGap : kOpenGap));
  updateGripperHint();
  renderWindow_->Render();
}

void MainWindow::stepGripper() {
  if (heldKeys_.isEmpty()) {
    gripperTimer_.stop();
    return;
  }
  // Distance from elapsed time, so the speed does not depend on the frame rate.
  const double dt = std::min(1e-9 * sinceLastStep_.nsecsElapsed(), kLongestStepS);
  sinceLastStep_.restart();
  Eigen::Vector3d direction_W = Eigen::Vector3d::Zero();
  for (int key : heldKeys_) {
    direction_W += moveDirection(key);
  }
  if (direction_W.isZero()) {
    return;  // opposite keys cancel
  }
  moveGripper(kGripperSpeed * dt * direction_W.normalized());
  renderWindow_->Render();
}

void MainWindow::moveGripper(const Eigen::Vector3d& move_W) {
  T_W_G_.pretranslate(move_W);
  shiftCamera(panes_[kSideView], move_W);

  gripperActor_->SetUserMatrix(viz::toVtkMatrix(T_W_G_));
  if (membrane_.isGrasped()) {
    membrane_.follow(T_W_G_);
    viz::updatePoints(membranePolyData_, membrane_.mesh());
    updateVisibility();
  }
  updateGripperHint();
  // Only camera moves reset near and far by themselves; without this a part moved
  // outside the old range would be cut off.
  for (auto& pane : panes_) {
    pane->ResetCameraClippingRange();
  }
}

bool MainWindow::recordDemo(const QString& dir, RecordView view) {
  const QDir out(dir);
  if (!out.mkpath(".")) {
    std::fprintf(stderr, "Cannot create %s\n", qPrintable(dir));
    return false;
  }
  auto* widget = static_cast<QVTKOpenGLNativeWidget*>(centralWidget());
  const double* viewport = kPaneLayout[kObserverView].viewport;  // origin bottom-left
  const bool allPanes = view == RecordView::kAllPanes;
  // Fixed steps instead of elapsed time, so the motion does not depend on how
  // fast frames are drawn.
  const double stepS = 1.0 / kDemoFps;

  int frame = 0;
  for (const DemoStep& step : kDemo) {
    if (step.pressSpaceFirst) {
      const bool wasGrasped = membrane_.isGrasped();
      toggleGrasp();
      if (membrane_.isGrasped() == wasGrasped) {
        std::fprintf(stderr, "The scripted grasp found no membrane vertex in reach\n");
        return false;
      }
    }
    const long frames = std::lround(step.seconds * kDemoFps);
    for (long k = 0; k < frames; ++k) {
      if (!step.direction_W.isZero()) {
        moveGripper(kGripperSpeed * stepS * step.direction_W.normalized());
      }
      renderWindow_->Render();

      QImage image = widget->grabFramebuffer();  // device pixels, origin top-left
      if (!allPanes) {
        const double w = image.width();
        const double h = image.height();
        image = image.copy(QRectF(QPointF(viewport[0] * w, (1.0 - viewport[3]) * h),
                                  QPointF(viewport[2] * w, (1.0 - viewport[1]) * h))
                               .toAlignedRect());
      }
      const int width = allPanes ? kAllPanesFrameWidth : kObserverFrameWidth;
      const QString path = out.filePath(QString("frame_%1.png").arg(frame, 4, 10, QChar('0')));
      if (!image.scaledToWidth(width, Qt::SmoothTransformation).save(path)) {
        std::fprintf(stderr, "Cannot write %s\n", qPrintable(path));
        return false;
      }
      ++frame;
    }
  }

  const perception::Visibility visibility =
      perception::measureVisibility(observerCamera_, referencePoints_W_, {&membrane_.mesh()});
  std::printf("Wrote %d frames (%.1f per second) to %s; visible %.1f %% at the end\n", frame,
              kDemoFps, qPrintable(out.absolutePath()), 100.0 * visibility.ratio());
  return true;
}

}  // namespace ofa::viewer
