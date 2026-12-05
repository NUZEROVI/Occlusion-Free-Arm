# Occlusion-Free Arm

![A gripper grasps the edge of a membrane and pulls it back; the share of the target the fixed camera can see rises from 0 % to 100 % and the target turns from red to green](docs/demo.gif)

A C++ simulation where a gripper grasps and pulls a soft membrane until a fixed camera can see the target behind it.

The GIF is the view of the fixed camera. The number at the bottom is the share of the target it can see.

**Status: v0.1.** The gripper floats in space and is moved from the keyboard. The plan for the next version is to mount it on a robot arm loaded from a URDF file, with forward and inverse kinematics written from scratch.

## Build

Tested on Ubuntu 24.04 with GCC 13.3. You need:

| | Version used | Notes |
|---|---|---|
| CMake | 3.29 | 3.24 or newer |
| Eigen | 3.4.0 | |
| Qt | 6.5.3 | Widgets, OpenGLWidgets |
| VTK | 9.3.1 | with the Qt support module (`VTK_GROUP_ENABLE_Qt` or `VTK_MODULE_ENABLE_VTK_GUISupportQt`) |
| GoogleTest | 1.18.0 | downloaded by CMake at configure time, checked against a SHA-256 |

Pass the install locations of Qt, VTK and Eigen in `CMAKE_PREFIX_PATH`:

```bash
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH="$HOME/Qt/6.5.3/gcc_64;/path/to/vtk;/path/to/eigen"
cmake --build build/release -j
ctest --test-dir build/release
```

Without Qt and VTK, `-DOFA_BUILD_GUI=OFF` builds and tests only the libraries that need nothing but Eigen (geometry, perception, sim).

## Run

```bash
scripts/fetch_bunny.sh             # downloads the Stanford Bunny into data/
./build/release/apps/viewer/ofa_viewer
```

Without the bunny, the viewer uses a sphere as the target.

The window shows the scene in four panes. Here is the same scripted run as the GIF at the top, in all four:

![The viewer's four panes during the scripted run: overview, observer camera, top view, and a side view that follows the gripper](docs/demo-panes.gif)

| Pane | What it shows |
|---|---|
| Overview (top left) | The whole scene: the fixed camera with its view frustum, the membrane, the target and the gripper. |
| Observer camera (top right) | What the fixed camera sees, with the visible share. This is the GIF at the top. |
| Top (bottom left) | The scene from above, for placing the gripper over the membrane in X and Y. |
| Side (bottom right) | A view along +Y that follows the gripper, for judging its height above the membrane. The text gives the gripper position, the distance to the nearest free membrane vertex, and what Space would do now. |

| Input | Action |
|---|---|
| ← → | move the gripper along X |
| ↑ ↓ | move it along Y |
| Page Up / Page Down | move it along Z |
| Space | grasp or release |
| drag, wheel | rotate or zoom the pane under the mouse |

The gripper turns green when Space would grasp something: a free membrane vertex is within 3 cm of the point between its fingertips. Other keys go to VTK's default handler, so `q` and `e` close the window.

On a laptop with switchable graphics the viewer may run on the integrated GPU. On NVIDIA PRIME you can choose the discrete GPU:

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ./build/release/apps/viewer/ofa_viewer
```

### Making the GIF

```bash
./build/release/apps/viewer/ofa_viewer --record frames/   # scripted run, one PNG per frame
python3 scripts/make_gif.py frames/ docs/demo.gif         # needs Pillow (apt: python3-pil)
```

Add `--all-panes` after `--record frames/` to save all four panes instead of the observer camera pane, as in `docs/demo-panes.gif`.

The scripted run moves the gripper in fixed time steps, so the motion does not depend on how fast the computer draws.

## How it works

**Scene.** The target is the Stanford Bunny, scaled to 0.3 m tall and standing on the ground. A 0.7 m square membrane is a grid of 29 × 29 vertices, 0.36 m above the ground. Its far edge is pinned, and from the fixed camera it hides the target completely.

**Visible share.**
- The program samples 2000 points on the target surface, spread by area.
- The reference points are the ones the camera would see with no membrane: inside the view frustum, facing the camera, and not hidden by the target itself. The bunny has 818 of them.
- Each frame, the segment from the camera to each reference point is tested against the membrane's triangles with the Möller–Trumbore ray–triangle test.
- The share is the number of clear segments divided by the number of reference points. It colours the target from red to green.

**Speed.** Testing every segment against every triangle took up to 14.6 ms per frame in a Release build, nearly all of a 60 fps frame. So the membrane triangles are first sorted into a 32 × 32 grid on the camera's image plane, after the light buffer of Haines and Greenberg. Each segment is then tested only against the triangles whose projection covers its point. Now a frame's visible share takes under 1 ms. The tests compare the result with testing every triangle.

**Pulling.** The pull is geometric, not physical: it is linear blend skinning with two transforms, the world and the gripper.
- On a grasp, the free vertices within 3 cm of the gripper are bound to it.
- Each vertex gets a weight `w = d_pin / (d_pin + d_grasp)`. The distances are to the nearest pinned and the nearest grasped vertex, measured on the flat sheet. So bound vertices follow the gripper fully, and pinned ones never move.
- Each frame, `p = p0 + w (M p0 − p0)`, where `M = T_W_G · (T_W_G at the grasp)⁻¹` carries points the way the gripper has moved since the grasp.

## Layout

| Folder | Contents |
|---|---|
| `libs/geometry` | poses, triangle meshes, the grid and sphere meshes, ray–triangle test, mesh placement (Eigen only) |
| `libs/perception` | observer camera, surface sampling, visible share (Eigen only) |
| `libs/sim` | the membrane: grasp, pull, release (Eigen only) |
| `libs/viz` | VTK adapters: mesh and matrix conversion, PLY reading, frustum, sight lines, gripper shape |
| `apps/viewer` | the Qt and VTK viewer |
| `scripts` | downloading the bunny, making the GIF |

## Tests

102 GoogleTest cases, run by CTest: geometry 31, perception 28, sim 17, viz 26. Among other things they check:
- ray–triangle hits on edges and vertices;
- the visible share for partial covers against a direct calculation with the cover's plane;
- the image grid against testing every triangle, on random sheets;
- grasped vertices keeping their place in the gripper frame after the gripper turns and moves;
- the grasp hint agreeing exactly with what a grasp would bind.

The viewer itself has no automated tests; it is checked by running it and with `--record`.

## Known limitations

- **Not physics.** The membrane has no gravity, no collisions and no stiffness. Edge lengths are not kept: at the end of the GIF the longest edge is 1.19 times its rest length, and many edges are shorter than at rest. The membrane and the gripper pass through the target and the ground. Physics, for example position-based dynamics (Müller et al.), is left for a later version.
- **The gripper does not hide anything** in the visible share; only the membrane does.
- **The gripper only translates.** Turning it comes with the arm.
- **The visible share is sampled.** It counts 818 surface points, not pixels, so one point is about 0.12 %.
- **First key press.** The first frame drawn after a key press can take about 0.6 s (seen with a Debug build of VTK). The gripper does not jump, because each step is capped at 0.1 s.

## References

- T. Möller and B. Trumbore. Fast, minimum storage ray-triangle intersection. *Journal of Graphics Tools* 2(1):21–28, 1997.
- E. A. Haines and D. P. Greenberg. The light buffer: a shadow-testing accelerator. *IEEE Computer Graphics and Applications* 6(9):6–16, 1986.
- N. Magnenat-Thalmann, R. Laperrière and D. Thalmann. Joint-dependent local deformations for hand animation and object grasping. *Graphics Interface '88*, 26–33, 1988.
- M. Müller, B. Heidelberger, M. Hennix and J. Ratcliff. Position based dynamics. *Journal of Visual Communication and Image Representation*, 2007. doi:10.1016/j.jvcir.2007.01.005
- G. Turk and M. Levoy. Zippered polygon meshes from range images. *SIGGRAPH '94*, 311–318, 1994.

## Third-party data and libraries

- **Stanford Bunny**: from the [Stanford 3D Scanning Repository](https://graphics.stanford.edu/data/3Dscanrep/), Stanford Computer Graphics Laboratory. It is not stored in this repository; `scripts/fetch_bunny.sh` downloads it and checks a SHA-256. The repository page allows research use and free redistribution, asks for credit to the Stanford Computer Graphics Laboratory, and rules out commercial use without permission.
- **Libraries**:
  - Qt: mostly LGPLv3.
  - VTK: BSD 3-Clause.
  - Eigen: mostly MPL2.
  - GoogleTest: BSD 3-Clause.

  None of them is copied into this repository.

## License

The source code and scripts are under the [MIT License](LICENSE). The GIFs in `docs/` show the Stanford Bunny, so the terms above apply to them as well: in particular, commercial use needs permission from Stanford.
