# Chapter 24 labs — Advanced Flight Control

This chapter tries the methods beyond Chapter 23's PID cascade on RD-2: LQR and MPC position
loops, geometric attitude control with differential-flatness feed-forward (with and without
drag), NDI, INDI and sliding-mode inner loops, an adaptive mass, a disturbance observer, fault
tolerance after a rotor failure (quad and hexacopter), and a drag model learned from a log. All
of them fly Chapter 20's model of RD-2 in Chapter 20's simulator. The LQR and MPC keep Chapter
23's ArduPilot-style attitude and rate loops (`rd2fc`); the other controllers replace the whole
cascade with one geometric controller (`rd2adv/direct.py`).

## What is where

| File | What it does |
|---|---|
| `acl.py` | Shared helpers: `fly` (runs a controller in Chapter 20's simulator), `wind` (Dryden gusts), `tilt_deg`, `track_metrics`, `save` / `load` of `results/`. |
| `rd2adv/plant.py` | RD-2's numbers from Chapter 20, `Mixer` (any number of rotors, healthy-motor mask, bounded least squares when a command does not fit) and `hex_frame` (RD-2 with six arms, PNPNPN). |
| `rd2adv/traj.py` | `FigureEight` (position, velocity, acceleration, jerk, snap, with a smooth start), `Hover`, `HoverLand`. |
| `rd2adv/outer.py` | `axis_model`, `feedforward`, `LQROuter`, `MPCOuter` (condensed QP, 30° octagon, disturbance estimate, qpOASES through CasADi), `TrackPos` / `AdvFC` (Chapter 23's controller with a new outer loop; `_ap_update_ne` is ArduPilot's horizontal loop with its limit-vector anti-windup), `fit_axis` for the identification. |
| `rd2adv/direct.py` | `DirectFC`: Lee's geometric controller, flatness feed-forward (`ref_attitude`, with `DragModel`), the inner loops `pid`, `ndi`, `indi`, `smc` (boundary layer `smc_phi`, 0 = sign), the disturbance observer (`dob`, `dob_tc`) and the adaptive mass (`adapt`, `adapt_gain`). |
| `rd2adv/ftc.py` | `equilibrium` (spinning hover with one rotor gone, Mueller and D'Andrea), `FTC` (the spinning controller), `MotorMonitor` (ESC rpm check), `AwareFC` (drops a failed motor from the mixer), `acai` (control-authority index). |
| `rd2adv/learn.py` | `residual_force` (air force from a log), `PhysDrag` (two-coefficient least squares), `MLP` (3-32-32-3 network in NumPy, Adam). |
| `compare/compare_lab.py` | Lab 24.1, Sections 24.1 and 24.2: `ident`, `compare`, `horizon`, `weights`. |
| `inner/inner_lab.py` | Lab 24.2, Sections 24.4 and 24.5: five inner loops against a CG shift, a wrong inertia and a chipped propeller. |
| `disturb/disturb_lab.py` | Lab 24.2, Sections 24.3, 24.5, 24.6 and 24.8: `payload`, `wind`, `flatness`, `learn`. |
| `ftc/ftc_lab.py` | Lab 24.3, Section 24.7: `acai`, `spin`, `quad`, `hex`. |
| `check_tools.py` | Section 24.9: 13 checks against python-control, SciPy, closed forms and Chapter 20's simulator. |
| `results/` | What the programs write; the figures (`figures/src/ch24/make_ch24.py`) read these files. |

## Running

From the book's folder, in the Chapter 3 Python environment with Chapter 20's `quadsim`,
Chapter 23's `rd2fc` and CasADi (`pip install casadi`; the book used 3.8.1):

```bash
python labs/ch24/check_tools.py                    # must print 13 of 13 checks pass (seconds)
python labs/ch24/compare/compare_lab.py ident      # about 1 minute; the others need its result
python labs/ch24/compare/compare_lab.py compare    # about 6 minutes
python labs/ch24/compare/compare_lab.py horizon    # about 12 minutes (the 2 s horizon is slow)
python labs/ch24/compare/compare_lab.py weights    # about 4 minutes
python labs/ch24/inner/inner_lab.py                # about 2 minutes
python labs/ch24/disturb/disturb_lab.py            # about 10 minutes (or name one part)
python labs/ch24/ftc/ftc_lab.py                    # about 7 minutes (acai and spin: seconds)
```

qpOASES prints a banner when CasADi builds a solver; the labs and the checks silence it at the
file-descriptor level, because it is written by C code that Python's `redirect_stdout` alone
cannot catch.

## What is measured, what is assumed, what is simulated

* **From Chapter 20's model (`labs/ch20/rd2model.py`):** mass 1.898 kg, inertia, hub positions,
  thrust and yaw coefficients, motor lag 86 ms, battery, rotor drag (μ 0.07) and body drag
  (C_D A 0.0229 m² sideways, 0.06 m² vertically), thrust limit 9.94 N per rotor at half charge.
* **From Chapter 23 (`labs/ch23/rd2fc`):** the ArduPilot attitude and rate loops and their gains
  (`RD2_RATE`), the position controller of the PID baseline, one roll unit = 3.572 N·m.
* **From ArduPilot's source (Copter 4.7.3):** the limit-vector anti-windup of the horizontal
  velocity loop (`AC_PosControl::NE_update_controller`), added here to Chapter 23's port after
  the fast lap showed integrator windup at the lean limit (399.6 cm without it, 52.1 cm with);
  `thrust_loss_check` (`ArduCopter/crash_check.cpp`) and the thrust boost for six or more
  motors (`AP_MotorsMatrix::check_for_failed_motor`).
* **From PX4's source (v1.18):** `CA_FAILURE_MODE`, `FD_ACT_EN`, `MOTFAIL_C2T`, `mc_nn_control`.
* **ASSUMED:** estimator noise seen by the position loops in Lab 24.1, 5 cm (1 s correlation)
  and 5 cm/s (0.1 s); the test cases (0.28 N·m CG shift, inertia 1.5 times the model, rotor 1
  thrust 0.7, a 0.6 kg payload, 8 m/s wind); the hexacopter's mass 2.15 kg and inertia
  (0.0209, 0.0265, 0.0385 kg·m²) and arm drag coefficient 2.5e-5; the failure monitor's 50 %
  threshold and 40 ms window; all controller gains (this chapter's choices, not flight-tested).
* **SIMULATED:** every flight. The drag the learner fits is Chapter 20's model, so the fit can
  only be as true as that model; on the real drone the fit must come from flight logs (R137).
  The quadcopter's failure results depend on the motor model and the gyro limit; the real
  ICM-42688-P measures ±2000 °/s, less than the 2,623 °/s the spin needs.

## With the real drone

* **R136:** keep ArduCopter's cascade; try MPC only on a companion computer, inner loops only
  through `AC_CustomControl` (`CC_TYPE`), with the standard controller selectable.
* **R137:** fit μ and C_D A from RD-2's logs (`residual_force` and `PhysDrag` work on any log
  with position, velocity, attitude, acceleration and rpm) before planning paths over 5 m/s.
* **R138:** INDI only with bidirectional DShot rpm from every ESC at the loop rate; measure the
  telemetry delay against the gyro on the bench first.
* **R139, R140:** RD-2 as a quad does not survive a rotor failure: parachute (Ch 41) for any
  flight near people; a heavy or over-people variant should be a PPNNPN hexacopter or a coaxial
  octocopter with rpm-based failure detection.
