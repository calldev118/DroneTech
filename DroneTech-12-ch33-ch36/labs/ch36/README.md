# Chapter 36 labs: fixed-wing UAV design and control

These labs take RD-3, the 2 m mapping aircraft of Chapters 6 to 8, from a sized concept to
a design that flies its survey in ArduPlane SITL. Lab 36.1 builds the v2 mass budget, the
constraint diagram, the power curve and the survey plan. Lab 36.2 is a vortex-lattice
method written for the book (`vlm.py`), checked against AeroSandbox, that gives RD-3's span
loading, neutral point, trim and lateral stability, and the coefficients for SITL. Lab 36.3
sizes the control surfaces and their servos. Lab 36.4 designs a reflexed airfoil with XFOIL
in the loop and a flying-wing RD-3. Lab 36.5 flies RD-3 in ArduPlane SITL: TECS with three
speed weights, a four-line survey in a 6 m/s crosswind with three guidance settings, and an
automatic landing. Lab 36.6 throws, catapults, lands and parachutes it. `check_tools.py`
checks the numbers the text uses against `sources/web-facts.md` and against the labs (106
checks).

## Software

| What | Where |
|---|---|
| ArduPlane 4.7.3 SITL | `tools/sitl/ardupilot` (Chapter 23), `build/sitl/bin/arduplane` |
| Python 3.13, NumPy 2.5.5, SciPy 1.18.1, pymavlink 2.4.50 | `tools/sitl/venv` |
| Matplotlib, AeroSandbox 4.2.10, NeuralFoil 0.3.3 | `tools/venv` |
| XFOIL 6.99 | `tools/xfoil` (Chapter 6; or set `XFOIL=/path/to/xfoil`) |

None of `tools/` is in git. SITL runs under `nice -n 15` at 8 times real speed. Run files
and logs go to `tools/sitl/run-ch36` (not in git; delete it to save space). `sitl36.py`
writes RD-3's coefficients as SITL's plane model (`results/rd3_sitl.json`) and sets the
parameter list of the design log. It uses `SIM_RATE_HZ` 600: at SITL's default 1,200 Hz
the ground model kept RD-3's pod on the ground in a crosswind (see `tecs_lab.py`).

## Run (from the book's root folder; `P=tools/sitl/venv/bin/python`, `V=tools/venv/bin/python`)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 36.1 | `$P labs/ch36/sizing_lab.py` | seconds | `results/sizing.json`, `sizing.npz` |
| 36.2 | `$V labs/ch36/aero_lab.py` | 1 min | `results/aero.json`, `aero.npz`, `aero_panels.npz`, `rd3_sitl.json` |
| 36.3 | `$V labs/ch36/surfaces_lab.py` (after 36.2) | 30 s | `results/surfaces.json` |
| 36.4 | `$V labs/ch36/wing_lab.py` | 1 min | `results/wing.json`, `wing.npz`, `rd3r10.dat` |
| 36.5 | `$P labs/ch36/tecs_lab.py` (after 36.2) | 7 min | `results/sitl.json`, `sitl_*.npz` |
| 36.6 | `$P labs/ch36/launch_lab.py` | seconds | `results/launch.json`, `launch.npz` |
| checks | `$P labs/ch36/check_tools.py` | 1 s | prints 106 checks |

`tecs_lab.py --tecs` repeats only the TECS tests; `--reanalyse` recomputes the statistics
from the saved runs. Values marked ASSUMED (the camera, the control-surface sizes and
throws, the flap effectiveness, the servo classes, the flying wing's margin and inertia,
the parachute's drag, grass friction, the throw speed) are listed at the end of
`sources/web-facts.md`; change them when you have the real numbers.

## Files

| File | What it is |
|---|---|
| `rd3.py` | RD-3 v2's numbers: geometry, parts and their positions, mass, CG, inertia, throws |
| `vlm.py` | The vortex-lattice method: horseshoe vortices, cosine spacing, controls, forces from the panels |
| `sitl36.py` | ArduPlane SITL helper: model file, parameters, catapult launch, mission upload, logging |
| `sizing_lab.py` ... `launch_lab.py` | Labs 36.1 to 36.6 |
| `check_tools.py` | Section 36.11: the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web or the autopilot source, with its quotation |

## Results on the book's server (Intel Xeon 2.2 GHz)

| Lab | Result |
|---|---|
| 36.1 | 3.188 kg, 62.5 N/m², stall 9.2 m/s; 69.6 W and 134 min at 16 m/s; GSD 2.35 cm from 120 m, lines 42.3 m apart, 313 ha (450 m lead-in) or 386 ha (150 m) per flight |
| 36.2 | Lift slope 4.628 (AeroSandbox 4.63); NP 108.4 mm, static margin 13 %; dihedral 3°: spiral doubles in 14.9 s, Dutch roll 1.42 s, ζ 0.17 |
| 36.3 | Ailerons ±15°: pb/2V 0.132, 121°/s at 16 m/s; elevator to stall at the forward CG −12.0°; rudder holds 14.6° of sideslip; aileron hinge 0.14 N·m at 27.5 m/s, 17 g servo |
| 36.4 | RD3-R10: k 1.906, Cm −0.0001, L/D 31.8 at cl 0.4 (SD7037 43.3); RD-3W trims with −4.3° of elevon (SD7037 −15.4°), short period 0.39 s |
| 36.5 | TECS w = 1: 40 m climb in 17 s, speed 14.9–16.8 m/s; survey in 6 m/s crosswind: crab 21°, worst 3.2 m off the line (period 17), 1.9 m (period 12), 0.3 m (450 m lead-in); landing sink 0.62 m/s, nose +1° |
| 36.6 | Hand throw ≥ 10 m/s; bungee to 14 m/s: 4.7 g on 3 m, 2.9 g on 5 m; belly slide 18.2 m, approach 429 m at 4°; parachute for 5 m/s 1.32 m across, 144 m drift |
