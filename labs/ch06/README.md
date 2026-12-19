# Chapter 6 labs — Aerodynamics Fundamentals and Airfoils

Everything runs in the `~/dt-venv` Python environment from Chapter 3 (NumPy, SciPy, Matplotlib).
Activate it first: `source ~/dt-venv/bin/activate`. RD-3's numbers and the properties of air live
in one place, `aero.py`. The XFOIL programs also need XFOIL itself (see below).

| Folder | What | Book |
|---|---|---|
| `bernoulli/` | `flow.py` — continuity and Bernoulli on a garden hose, RD-3's pitot tube and the MS4525DO sensor's resolution, true vs indicated airspeed at Leh, when air stops being incompressible | 6.1, Worked examples 6.1–6.2 |
| `reynolds/` | `reynolds.py` — Reynolds numbers from a fruit fly to an airliner, including RD-2's blade and RD-3's wing | 6.2, Worked example 6.3 |
| `boundary_layer/` | `bl.py` — the Blasius profile, laminar and turbulent thickness and skin friction on RD-3's wing, the dust on a ceiling fan | 6.3, Worked example 6.4 |
| `potential/` | `joukowski.py` — exact potential flow round a Joukowski airfoil: lift from circulation, and the equal-transit-time test with tracked air particles | 6.4 |
| `wing/` | `wing.py` — RD-3 in cruise and in a glide, stall speeds (sea level, R4 corner, Leh), the drag build-up and drag polar, best L/D; Prandtl's lifting line for three planforms | 6.4, 6.5, 6.8; Worked examples 6.5–6.7, 6.10 |
| `xfoil/` | `xfoilrun.py` — runs XFOIL from Python (polars, pressure, boundary layer, coordinates); **Lab 6.1:** `compare3.py` — three airfoils for RD-3; `re_effect.py` — the same airfoil from Re 40,000 to 1,000,000 and its laminar separation bubble; `airfoils/` — coordinate files from the UIUC database | 6.6–6.7, Worked examples 6.8–6.9, Lab 6.1 |
| `cfd/` | `lbm_cylinder.py` — a real (small) CFD run: lattice-Boltzmann flow past a cylinder, steady eddies at Re 40, a vortex street at Re 120; `mesh_size.py` — first-cell height for y+ = 1, cell counts and memory for 2D and 3D meshes | 6.9, Worked example 6.11 |

## Quick start

```bash
source ~/dt-venv/bin/activate
cd ~/DroneTech/labs/ch06
python3 aero.py                     # RD-3's basic numbers
python3 bernoulli/flow.py
python3 wing/wing.py                # Worked examples 6.5-6.7 and 6.10
python3 xfoil/compare3.py           # Lab 6.1 (needs XFOIL)
python3 cfd/lbm_cylinder.py         # about 3 minutes
```

## Installing XFOIL

XFOIL (Mark Drela, MIT, GPL) is a small program that computes the flow round a 2D airfoil,
including its boundary layer. In WSL Ubuntu: `sudo apt install xfoil`. The programs here find it
on the PATH, or at `tools/xfoil/usr/bin/xfoil` inside this book's folder, or wherever the `XFOIL`
environment variable points.

Some packaged builds stop at once with *Floating-point exception* (they are built to trap
harmless divisions by zero). If yours does, build the tiny library in this folder once and the
programs will load it automatically:

```bash
gcc -shared -fPIC -o xfoil/nofpe.so xfoil/nofpe.c
```

On Windows you can instead use **XFLR5** (André Deperrois, GPL), which contains XFOIL with a
graphical interface: *File → Direct Foil Design*, load the `.dat` files from `xfoil/airfoils`,
then *Batch analysis* at Re 274,000 with Ncrit 9.

## Lab 6.1 — choose RD-3's airfoil

1. Run `python3 xfoil/compare3.py`. It analyses NACA 2412, Clark Y and SD7037 at RD-3's
   Reynolds number (274,000) from −4° to 18° and prints a table: thickness, zero-lift angle,
   lift slope, maximum lift and stall angle, minimum drag, drag and L/D at RD-3's cruise lift
   coefficient (0.438), best L/D and the pitching moment. The polars are saved as CSV files
   in `xfoil/results/`.
2. Try other airfoils: `python3 xfoil/compare3.py --foils e387 s1223 "NACA 0012"`. Any
   coordinate file from the UIUC Airfoil Coordinates Database can be dropped into `airfoils/`.
3. Change the Reynolds number (`--re 150000` for a slower or smaller wing) and see which
   airfoil suffers most. `re_effect.py` does this systematically.
4. Write your choice in a short note: which airfoil, and why, naming at least drag at cruise,
   maximum lift (stall speed), thickness (room for a spar) and pitching moment (tail size).

Expected result at Re 274,000: SD7037 has the lowest drag at cruise (L/D 59 against 51–52),
Clark Y the highest maximum lift (1.40) and a flat bottom that is easy to build, NACA 2412
the smallest pitching moment. The book chooses SD7037 for RD-3 (Worked example 6.9).

## Generated files

`xfoil/results/*.csv` (polars) and `cfd/results/*.npz` (flow fields) are written by the
programs and used by the book's figures (`figures/src/ch06/make_ch06.py`).
