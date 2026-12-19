# Chapter 20 labs — Modelling Multirotor Dynamics

This chapter builds `quadsim`, RD-2's own flight simulator, in plain Python and NumPy. You will
use it through all of Part VI. Chapter 21 designs loops on its linear model, Chapter 22 feeds its
accelerometer and gyro outputs to estimators, and Chapters 23 and 24 replace its placeholder
controller with real ones.

## What is where

| File | What it does |
|---|---|
| `rd2model.py` | Every number of RD-2 v3: mass properties (Ch 10 CAD with Ch 14's Li-ion packs), rotor (Ch 7 data), motor (Ch 13), supply (Ch 14), drag (ASSUMED), each with where it came from. `python rd2model.py` prints them. |
| `quadsim/model.py` | The model: 6-DOF rigid body (Newton + Euler), rotor thrust with inflow, rotor drag, body drag, motors with back-EMF and commutation drop, battery sag, gyroscopic and reaction torques. RK4 and Euler steps. |
| `quadsim/alloc.py` | Effectiveness matrix, mixer (pseudo-inverse), clip, and a line-by-line Python port of PX4's sequential desaturation (MC_AIRMODE 0/1/2). Quad, hex (PNPNPN and PPNNPN) and octo layouts. Linear programming for the moments each frame can reach. |
| `quadsim/wind.py` | Steady wind plus Dryden turbulence (MIL-F-8785C low-altitude form). |
| `quadsim/ctrl.py` | A basic cascaded controller so the simulator can fly. It is a placeholder; Chapter 23 builds the real one. It has an `inject` hook for system identification. |
| `quadsim/sim.py` | Fixed-step loop, controller at its own rate with zero-order hold, events (e.g. motor failure), logging, CSV save/load. |
| `quadsim/linear.py` | Hover trim, numerical Jacobians A and B, linear simulation. |
| `checks/check_model.py` | Seven physics checks (hover balance, free fall, energy and momentum, Dzhanibekov flips, motor time constant, mixer inverse, damping formulas). Run it after every change to the model. |
| `lab201_fly.py` | **Lab 20.1**: take off, fly a 20 m square in 5 m/s gusty wind, land; or `--hover 8`, `--calm`. |
| `mixer/mixer_lab.py` | Saturation cases for four allocators; hex and octo with one rotor failed. |
| `linear/lin_lab.py` | **Lab 20.2**: eigenvalues and modes of a hovering RD-2; linear vs full model for three pulse sizes. |
| `sysid/sysid_lab.py` | **Lab 20.3**: thrust-stand fit, motor step (time constant, delay, braking), roll chirp like ArduCopter's SystemID mode, rotor and body drag from the accelerometer. |
| `results/` | What the programs write; the book's figures read these files. |

## Running

From the book's folder, in the `~/dt-venv` environment of Chapter 3:

```bash
python labs/ch20/rd2model.py              # the numbers
python labs/ch20/checks/check_model.py    # must say ALL PASS
python labs/ch20/lab201_fly.py            # Lab 20.1, about 30 s
python labs/ch20/mixer/mixer_lab.py
python labs/ch20/linear/lin_lab.py        # Lab 20.2
python labs/ch20/sysid/sysid_lab.py all   # Lab 20.3, about 2 minutes
```

The simulator runs at about half real time on a laptop (a 50 s flight takes about 25 s). It
uses a 2 ms RK4 step for flying and 1 ms for the chirp.

## What is measured, what is assumed, what is simulated

* **Computed from earlier chapters:** mass 1,897.6 g, inertia (Ixx 0.0149, Iyy 0.0205,
  Izz 0.0263 kg m²), rotor plane 75 mm above the CG, hover 5,152 rpm, K_T and K_Q from the UIUC
  propeller data, motor constants from the MN2212 datasheet, heave damping from blade-element
  theory with Ch 7's solidity.
* **ASSUMED:** rotor drag μ = 0.07 1/s and body drag area 0.0229 m². Together they give Ch 8's
  1.96 N at 8 m/s. Also assumed: vertical drag area 0.06 m², 2-D lift slope 5.7 per rad, and the
  pack's state of charge (half full).
* **SIMULATED:** every "measurement" in Lab 20.3 (except the Ch 14 stand file, itself a
  simulated example) comes from a hidden "true" RD-2 (`TRUTH` in `sysid_lab.py`). It has 12 %
  more roll inertia, a 3.5 % weaker propeller, 20 % heavier rotors and 30 % more rotor drag than
  the model. Replace the logs with your own (Chapter 39) and the same code measures your drone.

## With the real drone

* **Thrust stand:** use the CSV format of `labs/ch14/results/example_sweep.csv`.
* **Motor steps:** use bidirectional DShot rpm telemetry logged by the autopilot (ESC
  telemetry logs in both ArduPilot and PX4).
* **Chirp:** use ArduCopter mode 25 (SystemID) with `SID_AXIS = 10` (mixer roll). Set
  `SID_MAGNITUDE`, `SID_F_START_HZ`, `SID_F_STOP_HZ` and `SID_T_REC`, and read the SIDD log
  messages. Fly it only after Chapter 23's tuning, over grass, at a safe height.
* **Drag:** fly level legs at steady speeds in calm air and log the accelerometer. Then put the
  results into `EK3_DRAG_MCOEF` / `EK3_DRAG_BCOEF_X` (ArduPilot) or `EKF2_MCOEF` /
  `EKF2_BCOEF_X` (PX4), and the EKF can estimate wind from them (Chapter 22).
