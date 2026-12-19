# Chapter 23 labs — Multirotor Flight Control and Tuning

This chapter gives RD-2 its flight controller. `rd2fc` is a Python flight controller that
follows ArduCopter 4.7's control code closely: the `AC_PID` class (target, error and derivative
filters, D on the error, anti-windup with the mixer's limit flags and IMAX, feed-forward, the
SMAX slew limiter), the quaternion attitude controller with the thrust/heading split, the
square-root controller and the jerk-limited command model, the mixer with ArduPilot's priorities
and thrust linearisation with battery compensation, the position and altitude controllers with
hover learning, the gyro low-pass and harmonic notches, and the spool/ground-idle logic. It flies
Chapter 20's model of RD-2 in Chapter 20's simulator. Lab 23.1 runs each part of it, Lab 23.2
compares gyro filters and tunes the rate loops, and Lab 23.3 runs ArduCopter's real AUTOTUNE on
RD-2 in SITL and judges the result on the book's model.

## What is where

| File | What it does |
|---|---|
| `rd2fc/params.py` | ArduCopter 4.7 defaults (names and units as in the source), RD-2's real thrust curve from Chapter 20's motor model, the fitted `MOT_THST_EXPO`. |
| `rd2fc/pid.py` | `PID` (port of `AC_PID::update_all`) and `SlewLimiter` (port of `Filter/SlewLimiter.cpp`). |
| `rd2fc/shaping.py` | `sqrt_controller`, `shape_pos_vel_accel`, `shape_vel_accel` and friends (port of `AP_Math/control.cpp`). |
| `rd2fc/attitude.py` | `AttitudeControl`: command model, `thrust_heading_rotation_angles`, the yaw clamp and fade-out, sqrt attitude loop, three rate PIDs. |
| `rd2fc/motors.py` | `Motors`: the mixer (`output_armed_stabilizing` priorities and limit flags), battery compensation and thrust linearisation. |
| `rd2fc/position.py` | `PosControl`: horizontal sqrt position P → velocity PID → lean; vertical position → velocity → acceleration PID → throttle; command models. |
| `rd2fc/sensors.py` | `Gyro` (noise + rotor and blade-passage vibration following each motor's rpm) and `GyroFilter` (fixed, throttle or per-motor RPM notches + 2nd-order low-pass). |
| `rd2fc/fc.py` | `FlightController`: the 400 Hz loop and the modes (acro, stabilize, althold, pos, auto, att), throttle mix, spool down to ground idle, airmode, hover learning. |
| `fcl.py` | Shared lab helpers: `run` (fly a set-point function), `params`, RD-2's gain set `RD2_RATE`, `external_moment`, `step_info`, `save`. |
| `cascade/cascade_lab.py` | Section 23.1, Lab 23.1: rate, angle, velocity and position steps (raw and shaped). |
| `pid/pid_lab.py` | Section 23.2, Lab 23.1: P / PI / PID with a payload shift, derivative kick, feed-forward, windup (branch snag). |
| `attitude/att_lab.py` | Section 23.3, Lab 23.1: upset recovery (split vs textbook), `ATC_INPUT_TC`, the sqrt curve. |
| `mixer/mixer_lab.py` | Section 23.4, Lab 23.1: mixer saturation cases, PX4's allocator with `MC_AIRMODE` 0/1/2, the zero-throttle dive with and without airmode. |
| `thrust/thrust_lab.py` | Section 23.5, Lab 23.1: thrust curve fits, loop gain across throttle, battery compensation, roll steps on an empty battery. |
| `position/pos_lab.py` | Section 23.7, Lab 23.1: 30 m square in Auto (calm and 5 m/s gusty wind), AltHold climb, hover learning, the take-off dip. |
| `filters/filter_lab.py` | Section 23.6, Lab 23.2: four gyro-filter set-ups on a vibrating RD-2 at 2 kHz; spectra, vibration left, motor noise, phase margin. |
| `tuning/tune_lab.py` | Section 23.8, Lab 23.2: roll unit in N·m, margins of the default / Ch 21 / RD-2 gains, P and D sweeps, the five tuning signatures. |
| `sitl/autotune_sitl.py` | Lab 23.3: writes RD-2's SITL frame (`rd2_sitl.json`) and `rd2.parm`, flies ArduCopter SITL, runs AUTOTUNE (roll, pitch), lands in AUTOTUNE to save the gains, parses `ATUN`. |
| `sitl/check_gains.py` | Lab 23.3: judges AUTOTUNE's gains on three plants (SITL's, RD-2's model, Lab 21.1's truth) and with steps in this chapter's simulator. |
| `check_tools.py` | Section 23.10: 14 checks of `rd2fc` against closed forms, SciPy and python-control. |
| `results/` | What the programs write; the figures (`figures/src/ch23/make_ch23.py`) read these files. |

## Running

From the book's folder, in the Chapter 3 Python environment (NumPy, SciPy, python-control) with
Chapter 20's `quadsim`:

```bash
python labs/ch23/check_tools.py             # must print 14 of 14 checks pass (seconds)
python labs/ch23/cascade/cascade_lab.py     # about 40 s
python labs/ch23/pid/pid_lab.py             # about 1 minute
python labs/ch23/attitude/att_lab.py        # about 40 s
python labs/ch23/mixer/mixer_lab.py         # about 30 s
python labs/ch23/thrust/thrust_lab.py       # about 40 s
python labs/ch23/position/pos_lab.py        # about 2 minutes
python labs/ch23/filters/filter_lab.py      # Lab 23.2, about 3 minutes (2 kHz simulation)
python labs/ch23/tuning/tune_lab.py         # Lab 23.2, about 3 minutes
```

Lab 23.3 needs Chapter 3's ArduPilot SITL build (ArduCopter 4.7, linked as `tools/sitl/ardupilot`
as Appendix I shows) and its Python environment with pymavlink:

```bash
tools/sitl/venv/bin/python labs/ch23/sitl/autotune_sitl.py          # 2 to 3 minutes
tools/sitl/venv/bin/python labs/ch23/sitl/autotune_sitl.py --parse  # re-read the last log
python labs/ch23/sitl/check_gains.py                                # then judge the gains
```

`autotune_sitl.py` runs SITL at five times real speed with `nice`, in its own folder
(`tools/sitl/run-ch23`), stops only its own process group (also on Ctrl-C), and keeps re-sending
the RC override, because at speed-up 5 an override expires after 0.6 s of wall time and ArduCopter
then sees zero throttle and refuses AUTOTUNE. SITL strips a leading `/` from file paths, so the
frame file is copied into the run folder and passed by its bare name.

## What is measured, what is assumed, what is simulated

* **From ArduPilot's source (`tools/sitl/ardupilot`, Copter 4.7.3):** all defaults in
  `rd2fc/params.py` (`AC_AttitudeControl_Multi.h`, `AC_AttitudeControl.cpp`, `AC_PosControl.cpp`,
  `AP_MotorsMulticopter.cpp`, `AP_InertialSensor`); the PID update (`AC_PID.cpp`), the slew limiter,
  the sqrt controller and command models (`AP_Math/control.cpp`); the thrust/heading split, yaw
  clamp and 30°/60° fade (`AC_AttitudeControl.cpp`); mixer priorities (`AP_MotorsMatrix.cpp`);
  thrust linearisation and compensation (`AP_Motors_Thrust_Linearization.cpp`); throttle-zero
  debounce 400 ms (`ArduCopter/radio.cpp`), ground idle and spool time, throttle mix choice
  (`land_detector.cpp`); hover learning time constant 10 s; AUTOTUNE stages, `AGGR` 0.075 and gain
  saving on disarm (`AC_AutoTune.cpp`); SITL frame keys and physics (`SIM_Frame.cpp`,
  `SIM_Motor.cpp`).
* **From PX4's source (`tools/sitl/PX4-Autopilot`, v1.18):** rate controller with D on the
  measurement and its anti-windup (`rate_control.cpp`), `MC_YAW_WEIGHT` 0.4, `MC_AIRMODE`, the
  allocator's priorities (Chapter 20's port in `quadsim/alloc.py`), `MPC_*` position defaults,
  dynamic-notch and filter parameters, the auto-tuner.
* **From Chapter 20's model (`labs/ch20/rd2model.py`):** RD-2's mass, inertia, arm, rotors, motor
  model (86 ms lag), battery and drag; the thrust curve fitted here (`MOT_THST_EXPO` 0.067 at
  16.8 V); one unit of roll output = 3.572 N·m at hover.
* **ASSUMED:** gyro vibration 0.05 rad/s per motor at the rotor frequency and 0.20 rad/s at blade
  passage at hover, growing with speed squared (Chapter 21's values); the payload shift (15 mm),
  branch snag (spring 40 N·m/rad to −40° for 4 s), gust sizes and upset attitude used as tests;
  RD-2's gain set (`RD2_RATE`) is this chapter's design, not a flight-tested tune.
* **SIMULATED:** every flight (Chapter 20's simulator, Dryden wind seed as in Lab 20.1). The SITL
  plant has no motor lag (only an optional slew limit), one rotational damping number for all
  axes and a fixed yaw torque of 0.05 × arm × thrust: that is why its AUTOTUNE result has too
  little margin on RD-2's model.

## With the real drone

* **Gains (R129):** `ATC_RAT_RLL_P` = `I` 0.09, `D` 0.0036; `ATC_RAT_PIT_P` = `I` 0.12, `D` 0.0050;
  first flights at 75 % of these.
* **Motors (R130):** `MOT_THST_EXPO` 0.07 (refit from the thrust stand), `MOT_BAT_VOLT_MAX` 16.8,
  `MOT_BAT_VOLT_MIN` 13.2, `MOT_HOVER_LEARN` 2.
* **Filters (R131):** fly first with `INS_GYRO_FILTER` 20 and the batch sampler
  (`INS_LOG_BAT_MASK`), then `INS_HNTCH_ENABLE` 1, `MODE` 3, `OPTS` bit 1, `HMNCS` 3 and the
  low-pass at 40 Hz; check with ArduPilot's Filter Review tool.
* **Modes (R133):** `FLTMODE_CH` 5: AltHold, Loiter, Auto in slots 1, 4, 6; `RC7_OPTION` 4 (RTL),
  `RC8_OPTION` 18 (Land), `RC9_OPTION` 17 (AutoTune, tuning flights only).
* **AUTOTUNE (R134):** only on the real drone, after a stable manual tune, over grass; keep the
  result only if `check_gains.py` with the measured model gives at least 45° of phase margin.
