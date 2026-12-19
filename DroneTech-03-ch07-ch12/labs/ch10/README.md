# Chapter 10 labs — Airframe Design and CAD

Two kinds of program live here.

- **Plain Python** (layout, mass, vibration, the 2-D FEM, topology, DFA): run in the `~/dt-venv`
  environment from Chapter 3 (NumPy, SciPy, Matplotlib). `source ~/dt-venv/bin/activate`, then
  e.g. `python3 labs/ch10/layout/layout.py` from the book's folder.
- **FreeCAD scripts** (the CAD model, drawing, renders, FEA): run inside FreeCAD 1.0 or later
  (the book used 26.3), which brings its own Python, Gmsh and CalculiX.

## Installing FreeCAD

- **Windows:** download the installer from `freecad.org` and install it. Run a script
  without a window from a Command Prompt:
  `"C:\Program Files\FreeCAD 1.0\bin\freecadcmd.exe" labs\ch10\cad\rd2_frame.py`
  (adjust the folder to your version), or in the FreeCAD window: *Macro > Macros… >* choose the file
  *> Execute*.
- **Linux or WSL:** download the AppImage, make it executable, and either run it directly or unpack
  it into `tools/freecad/squashfs-root` (`./FreeCAD.AppImage --appimage-extract`) and use the
  wrapper `tools/freecad/fc.sh`, which keeps FreeCAD's settings inside the book's folder:
  `tools/freecad/fc.sh freecadcmd labs/ch10/cad/rd2_frame.py`.
  Scripts that need the window (`drawing.py`, `render.py`) need a display: WSLg on Windows 11
  provides one; on a server use a virtual one, `Xvfb :98 &` then `DISPLAY=:98 tools/freecad/fc.sh freecad ...`.

## Run order

Each step reads what the one before wrote, so run them in this order:

1. `RD2_V=1 fc.sh freecadcmd labs/ch10/cad/rd2_frame.py` — version 1 of the frame (before the
   lightening pass), for the comparison; then the same without `RD2_V=1` for version 2.
2. `fc.sh freecadcmd labs/ch10/cad/motor_mount.py` — the parametric motor mount.
3. `fc.sh freecad labs/ch10/cad/drawing.py` — its TechDraw drawing (needs the window).
4. `fc.sh freecad labs/ch10/cad/render.py` — renders and screenshots for the book (needs the window).
5. `fc.sh freecadcmd labs/ch10/fea/mount_fem.py` — FEA of motor mount revs A and B;
   `FEA_CONVERGE=1 fc.sh freecadcmd labs/ch10/fea/mount_fem.py` — the mesh study (slow: the
   finest mesh has 260,000 nodes).
6. Plain Python, any order: `layout/layout.py`, `layout/rd3_layout.py`, `mass/mass_props.py`,
   `vibration/isolation.py`, `fea/fem2d.py`, `topo/top88.py` (20 s), `dfa/dfa.py`.
7. The book's figures: `tools/build.sh figures 10` (runs `figures/src/ch10/make_ch10.py`).

## Programs

| File or folder | What | Book |
|---|---|---|
| `layout/rd2_geometry.py` | RD-2's sizes in one place: wheelbase, plates, clamps, motor mount, legs, rails, battery, camera, mast; version 1 or 2 (`RD2_V`). Read by the CAD scripts and the layout checks | 10.2, 10.3 |
| `layout/layout.py` | Propeller spacing, tip-over, camera view, compass field, IMU offset, the arm's frequency with its real clamp, and with the motor mount as a series spring | 10.2–10.3, 10.6–10.7; Worked examples 10.1, 10.3–10.5, 10.7, 10.10, 10.12 |
| `layout/rd3_layout.py` | RD-3's pod on one deck (Chapter 8) and on two decks: battery marks, clashes, CG for each payload, tail volumes. Uses `labs/ch08/flight.py` | 10.2, Worked example 10.6 |
| `cad/rd2_frame.py` | The whole of RD-2 in FreeCAD: 69 parts, the battery placed for a centred CG; writes `results/rd2_frame.FCStd`, `.step`, `stl/`, `dxf/`, `rd2_mass.json` | 10.3, 10.5, Worked example 10.2 |
| `cad/motor_mount.py` | **Lab 10.1:** the motor mount as a parametric Part Design body driven by the `Params` spreadsheet | 10.5, Lab 10.1 |
| `cad/drawing.py` | The mount's TechDraw drawing RD2-MM-01 rev B (PDF and SVG) | 10.5 |
| `cad/render.py` | Renders and FreeCAD screenshots for the book | 10.3, 10.5, 10.7 |
| `mass/mass_props.py` | Mass against the budget, frame part list, CG and inertia in body axes, comparison with Chapter 5, flight-time cost, version 1 against 2 | 10.6, Worked example 10.9 |
| `vibration/isolation.py` | Transmissibility; flight-controller grommets for 15–120 Hz mounts, sag and rocking; gimbal balls; a car's engine mounts | 10.4, Worked example 10.8 |
| `fea/fem2d.py` | A complete 2-D finite-element program (plane-stress quadrilaterals) for a strip with a hole, checked against Heywood's formula on five meshes | 10.7, Worked example 10.11 |
| `fea/mount_fem.py` | FreeCAD FEM + Gmsh + CalculiX on the motor mount, revs A and B; `FEA_CONVERGE=1` for the mesh study | 10.7, Worked example 10.12, Lab 10.1 |
| `topo/top88.py` | Topology optimisation (SIMP, after the "88-line" code of Andreassen et al. 2011) of a bracket | 10.7, Worked example 10.13 |
| `dfa/dfa.py` | Parts lists and assembly times of versions 2 and 3, the DFA index, field arm swap, the arm clamp's grip against the gyroscopic moment | 10.3, 10.8, Worked example 10.14 |

## Notes

- Masses of printed parts use an effective density (PA-CF 1.17 g/cm³ × 0.50 for walls and 25 %
  infill; see Chapter 9). Weigh your own prints and correct `rd2_geometry.py`.
- Bought parts (motors, battery, camera, electronics) are simple shapes of the right size and mass.
  The wiring (90 g) is a ring round the centre.
- CAD axes are x forward, y left, z up; flight-dynamics body axes are x forward, y right, z down.
  `mass_props.py` converts with R = diag(1, −1, −1), which flips the sign of Ixy and Ixz.
- The FEA uses one modulus (along the print lines). A printed part is weaker and softer across its
  layers; the strength check allows for half the strength across them. The peak stresses sit at
  sharp inside corners and grow with mesh refinement (a singularity); compare revisions on the same
  mesh, or add fillets. The displacements converge.
- Gmsh meshes with several threads, so a re-run can make a mesh a few nodes different from the
  book's (34,102 nodes for rev A in one re-run, against the book's 34,112). The results then move
  by under 0.5 %: rev B's peak came out 2.69 MPa against the book's 2.70.
- The arm's frequency and the mount's stiffness are predictions: tap-test the real arm (Chapter 39).
- FreeCAD changes between versions. The scripts were written for 26.3 and use only features present
  since 1.0; if a call fails on your version, do the same step by hand in the workbench (Lab 10.1).
- Nothing here writes outside `labs/ch10`, `images/ch10` and `figures/out/ch10`.
