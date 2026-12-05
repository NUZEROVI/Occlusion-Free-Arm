#pragma once

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace ofa::viz {

// Two-finger gripper made of boxes, in its own frame G, in metres. The TCP is
// the origin, midway between the fingertips; +Z_G points along the fingers
// towards the tips, and the fingers open along X_G. The defaults are the M2
// design.
struct GripperShape {
  double fingerThickness = 0.01;  // along X_G
  double fingerWidth = 0.02;      // along Y_G; the palm is as wide
  double fingerLength = 0.06;     // along Z_G
  double palmLength = 0.06;       // along X_G
  double palmThickness = 0.015;   // along Z_G
};

// Three boxes, each 8 points and 6 quads facing outward: the palm, the finger
// on the -X_G side, then the one on the +X_G side. The fingers' inner faces
// are at x = -gap / 2 and +gap / 2 and their tips at z = 0; the palm sits on
// top of them, centred on Z_G.
vtkSmartPointer<vtkPolyData> makeGripper(const GripperShape& shape, double gap);

}  // namespace ofa::viz
