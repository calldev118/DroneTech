# Chapter 21 labs — Control Systems Fundamentals

This chapter designs RD-2's roll controller (angle P around a rate PID) with classical control.
It uses transfer functions, step responses, the root locus, Bode margins, discrete time and
digital filters, and tests the design on a simulated one-axis roll rig. The rig is built from
Chapter 20's `quadsim` model, so its motors, rotors and battery are RD-2's own. Chapter 22
supplies the angle estimate the real drone needs, and Chapter 23 tunes the full controller in
flight.

## What is where

| File | What it does |
|---|---|
| `ctl.py` | RD-2's roll plant numbers (J, rotor damping, motor lag, roll authority, ArduPilot's roll unit), the starting gains, the hidden truth, and small control tools written from the chapter's equations: polynomial transfer functions, the PID, the gyro filters, delay, frequency response, margins, step data. |
| `basics/basics.py` | Sections 21.1–21.3: the geyser shower, the sensitivity example, the plant in transfer-function and state-space form, second-order specs and the angle-loop rule. |
| `locus/root_locus.py` | Section 21.4: root loci of angle-only P, of the cascade and of the pendulum rig; Routh's limit; the cascade's stable range. |
| `bode/margins.py` | Section 21.5: Bode data, crossover, phase and gain margins, delay margin, phase budget, sensitivity peak, the Kp sweep, the hidden truth, the angle loop. |
| `discrete/loop_rate.py` | Section 21.6 and **Lab 21.3**: s to z, digital PI coefficients, phase margin against loop rate (RD-2 and an ASSUMED racing quad), aliasing, and six rig runs at 50 Hz–1 kHz. |
| `filters/biquad.py` | Section 21.7 and **Lab 21.2**: Python ports of ArduPilot's `LowPassFilter`, `LowPassFilter2p` and `NotchFilter`; their cost at crossover; a realistic gyro signal filtered three ways. |
| `ctrb/ctrb_obsv.py` | Section 21.8: controllability and observability rank tests for the rig and for Chapter 20's 16-state hover model with different motors and sensors. |
| `rig/rig1dof.py` | **Lab 21.1**: the roll rig (bearing at or below the CG, optional CG offset) with Chapter 20's physics at 8 kHz, and the digital cascade (D on the measured rate, integrator clamp, gyro filters, optional notch). |
| `check_tools.py` | Section 21.9: checks the book's own functions against python-control and SciPy (14 checks). |
| `results/` | What the programs write; the book's figures read these files. |

## Running

From the book's folder, in the `~/dt-venv` environment of Chapter 3, with python-control added
(`pip install control`):

```bash
python labs/ch21/check_tools.py            # must print 14 of 14 checks pass
python labs/ch21/basics/basics.py
python labs/ch21/locus/root_locus.py
python labs/ch21/bode/margins.py
python labs/ch21/ctrb/ctrb_obsv.py
python labs/ch21/rig/rig1dof.py            # Lab 21.1, about 3 minutes (or one run: step)
python labs/ch21/filters/biquad.py         # Lab 21.2, a few seconds
python labs/ch21/discrete/loop_rate.py     # Lab 21.3, about 2 minutes (quick: two runs)
```

Each rig run integrates the physics at 8 kHz with RK4, so a 4 s run takes about 17 s on a laptop.
`rig1dof.py` names: `step`, `truth`, `offset_pi`, `offset_p`, `big`, `kang10`, `kang20`,
`pend_open`, `pend_closed`, or `all`.

## What is measured, what is assumed, what is simulated

* **From earlier chapters (computed):** roll inertia Ixx 0.01491 kg m² (Ch 10 CAD, Ch 20),
  rotor damping b = 4 (dT/dV) y² = 0.0224 N m s/rad (Ch 7 and Ch 20), motor time constant
  85.8 ms (Ch 20 model), roll authority 2.645 N m at hover and 3.162 N m per ArduPilot roll unit
  (Ch 20 mixer), hover 5,152 rpm (blade passage 171.7 Hz).
* **ASSUMED:** ESC delay 1 ms; rotor vibration felt by the gyro, 0.05 rad/s at the rotor
  frequency and 0.20 rad/s at blade passage per motor; the geyser shower's 4 s dead time and
  2 s mixing lag; the racing quad (J 0.0015 kg m², motor lag 25 ms, its gains and filters);
  the Earth's field direction for the compass (0.40 north, 0.10 down, normalised).
* **SIMULATED:** every "measurement" comes from the rig model. The hidden truth (`ctl.TRUTH`)
  has 12 % more inertia, a 103 ms motor lag and a 3 ms ESC delay. Differential thrust on the rig
  is 7.5 % stronger than the thrust map, because the battery sags less in a roll than when all
  four motors speed up (`rig1dof.actuator_gain`).
* **Verified in the autopilots' source code** (`tools/sitl`): ArduCopter rate gains 0.135 /
  0.135 / 0.0036, IMAX 0.5, filters 20 Hz, angle P 4.5, `INS_GYRO_FILTER` 20 Hz, loop 400 Hz,
  harmonic notch parameters; PX4 v1.18 `MC_ROLLRATE_P` 0.15, `_I` 0.2, `_D` 0.003, `MC_ROLL_P`
  4.0, `IMU_GYRO_CUTOFF` 40 Hz, `IMU_DGYRO_CUTOFF` 20 Hz, `IMU_GYRO_RATEMAX` 400 Hz.

## With the real drone

* **Starting gains (ArduCopter):** `ATC_RAT_RLL_P` 0.095, `ATC_RAT_RLL_I` 0.095,
  `ATC_RAT_RLL_D` 0.0032, `ATC_ANG_RLL_P` 4.5 (same for pitch). Check any change with
  `margins.py` first (R120), and test on a rig or tether before free flight.
* **Real plant:** replace the plant numbers in `ctl.py` with the chirp fit of Lab 20.3 flown on
  the real RD-2 (R115) and rerun `margins.py`; R117 asks for PM ≥ 45° and GM ≥ 6 dB.
* **Real vibration:** record raw gyro data with ArduPilot's batch sampler (`INS_LOG_BAT_MASK`)
  and feed it to `biquad.py` instead of the simulated signal; then set the harmonic notch
  (`INS_HNTCH_*`, mode 3 = ESC telemetry) from its spectrum (R119).
* **Real timing:** read `SCHED_LOOP_RATE`, `INS_FAST_SAMPLE` and `INS_GYRO_RATE` from the
  board, and measure the delay from a gyro sample to a motor change on the bench (R118).
