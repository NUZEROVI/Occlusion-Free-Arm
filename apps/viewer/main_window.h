#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>
#include <QElapsedTimer>
#include <QMainWindow>
#include <QSet>
#include <QString>
#include <QTimer>
#include <vtkActor.h>
#include <vtkCornerAnnotation.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkLookupTable.h>
#include <vtkNew.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>

#include "ofa/geometry/pose.h"
#include "ofa/geometry/triangle_mesh.h"
#include "ofa/perception/observer_camera.h"
#include "ofa/sim/membrane.h"

class vtkProp;

namespace ofa::viewer {

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);

  // What recordDemo saves of each frame.
  enum class RecordView { kObserverCamera, kAllPanes };

  // Plays the scripted demo and saves `view` of each frame as frame_NNNN.png
  // in `dir`. Call it once the window is shown. Returns false, after a
  // message on stderr, if a frame cannot be written or a scripted grasp finds
  // nothing in reach.
  bool recordDemo(const QString& dir, RecordView view);

 protected:
  // Takes the gripper keys before the VTK widget sees them.
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  // The same scene from four view cameras, one pane per quarter of the window.
  enum Pane { kOverview, kObserverView, kTopView, kSideView, kPaneCount };

  void setUpPanes();
  void addToAllPanes(vtkProp* prop);
  void addGroundGrid();
  void addWorldAxes();
  void addTarget();
  void addMembrane();
  void addGripper();
  void addObserverCamera();
  void setUpVisibility();
  void createToolBar();
  void setFrustumVisible(bool visible);
  void setSightLinesVisible(bool visible);
  void updateVisibility();  // does not render
  void resetViews();        // does not render
  void updateGripperHint();  // does not render
  void toggleGrasp();
  void stepGripper();  // one timer tick while a move key is held
  void moveGripper(const Eigen::Vector3d& move_W);  // does not render

  // Single sources for both drawing and the visibility computation.
  perception::ObserverCamera observerCamera_;
  geometry::TriangleMesh target_;
  sim::Membrane membrane_;
  geometry::Pose T_W_G_ = geometry::Pose::Identity();  // the gripper; moved by the keyboard
  // Fixed while the observer camera and the target stay where they are.
  std::vector<Eigen::Vector3d> referencePoints_W_;

  vtkNew<vtkGenericOpenGLRenderWindow> renderWindow_;
  std::array<vtkNew<vtkRenderer>, kPaneCount> panes_;
  vtkNew<vtkActor> frustumActor_;
  vtkNew<vtkActor> targetActor_;
  vtkNew<vtkLookupTable> ratioColours_;  // visible ratio 0..1 to red..green
  vtkNew<vtkCornerAnnotation> ratioText_;
  vtkNew<vtkPolyDataMapper> sightLinesMapper_;
  vtkNew<vtkActor> sightLinesActor_;
  vtkSmartPointer<vtkPolyData> membranePolyData_;  // points rewritten as the membrane moves
  vtkNew<vtkPolyDataMapper> gripperMapper_;
  vtkNew<vtkActor> gripperActor_;
  vtkNew<vtkCornerAnnotation> gripperText_;

  QSet<int> heldKeys_;  // move keys now held down
  QTimer gripperTimer_;
  QElapsedTimer sinceLastStep_;
};

}  // namespace ofa::viewer
