# Chapter 4 labs — Mathematics for Drone Engineering

Everything runs in the `~/dt-venv` Python environment from Chapter 3
(NumPy, SciPy, Matplotlib, pymavlink). Activate it first: `source ~/dt-venv/bin/activate`.

| Folder | What | Book |
|---|---|---|
| `vectors/` | `vectors_demo.py` — wind triangle, tilt to accelerate, dot and cross products, GPS lever arm | 4.1, Worked examples 4.1–4.2 |
| `matrices/` | `mixer.py` — quad X effectiveness matrix, mixer (inverse), singular "all CCW" quad, hexacopter pseudo-inverse; `eigen_altitude.py` — eigenvalues of an altitude loop | 4.2, 4.9, Worked example 4.3 |
| `calculus/` | `derivative_noise.py` — why differentiating a noisy barometer fails | 4.3 |
| `laplace/` | `poles_steps.py` — first- and second-order step responses, overshoot and settling formulas checked with SciPy | 4.4, Worked example 4.4 |
| `frames/` | `frames_demo.py` — length of a degree, metres ↔ lat/lon, NED ↔ ENU, a sensor soldered at 270° | 4.5, Worked example 4.5 |
| `rotations/` | **Lab 4.1:** `rotlib.py` (rotation library), `test_rotlib.py` (9 tests, checked against SciPy), `attitude_viz.py` (3D drone at any attitude, sequence, replay, live from SITL) | 4.6, Worked example 4.6, Lab 4.1 |
| `noise/` | `noise_stats.py` — datasheet noise → σ, 68–95–99.7, averaging, fusing baro and GPS, gyro random walk | 4.7, Worked example 4.7 |
| `numerics/` | `integrators.py` — Euler, semi-implicit Euler (ArduPilot SITL) and RK4 on a falling RD-2 and a spring | 4.8, Worked example 4.8 |
| `lsq/` | `earth_field.py` — Earth's field from ArduPilot's IGRF table; `mag_calibration.py` — compass calibration by linear least squares | 4.8, Worked example 4.9 |
| `optim/` | `gradient_descent.py` — the same calibration by gradient descent, Gauss–Newton and Levenberg–Marquardt | 4.9 |
| `sitl/` | `record_attitude.py` (records a SITL flight), `check_with_autopilot.py` (checks this chapter's maths against ArduPilot), `sample_run/` (our recorded flight) | Lab 4.1 |

## Quick start

```bash
source ~/dt-venv/bin/activate
cd ~/DroneTech/labs/ch04
python3 rotations/test_rotlib.py              # 9 tests passed
python3 rotations/attitude_viz.py --sequence --yaw 40 --pitch 25 --roll 30
python3 vectors/vectors_demo.py
python3 matrices/mixer.py
python3 numerics/integrators.py
python3 lsq/mag_calibration.py
python3 sitl/check_with_autopilot.py sitl/sample_run
```

`earth_field.py` reads ArduPilot's table from `~/ardupilot/libraries/AP_Declination/tables.cpp`
(the ArduPilot checkout from Chapter 3); give another path with `--tables`.

## Lab 4.1 — your own rotation library, checked against a real autopilot

1. Run `rotations/test_rotlib.py`. Then break something on purpose (swap two lines of
   `q_mul`) and watch which tests fail.
2. Draw attitudes with `attitude_viz.py`. Try `--pitch 90` with different roll and yaw:
   gimbal lock.
3. Start ArduPilot SITL (Chapter 3), then in two more terminals:

   ```bash
   python3 sitl/record_attitude.py --connect tcp:127.0.0.1:5763 --out myrun
   python3 ../ch03/sitl/fly_mission.py
   ```

4. `python3 sitl/check_with_autopilot.py myrun` — compare with our results below.
5. Optional, live: `python3 rotations/attitude_viz.py --live tcp:127.0.0.1:5763` while flying.

Our run (ArduCopter 4.7.3 SITL, Lab 3.1 mission, 25 Hz):

```
1. quaternion -> Euler, ours vs ArduPilot (3522 samples): max difference 0.00001 deg
   largest angles in the flight: roll 24.2, pitch 30.0 deg
   estimator reset at t = 4.48 s: attitude jumped 19.8 deg with no gyro rotation
   estimator reset at t = 5.92 s: attitude jumped 19.8 deg with no gyro rotation
   estimator reset at t = 49.00 s: attitude jumped 2.4 deg with no gyro rotation
2. attitude from gyro rates only, from t = 46.0 s for 98 s at 25 Hz:
   worst error quaternion 9.15 deg, naive Euler sum 44.48 deg
3. battery: trapezoid integral of current = 763 mAh, autopilot's own count = 762 mAh; peak current 40.1 A
4. lat/lon -> north/east vs LOCAL_POSITION_NED (max distance 110.6 m):
   ArduPilot sphere 6,378,100 m   max error   1.38 cm
   PX4 sphere 6,371,000 m         max error  12.52 cm
   WGS84 local radii              max error  34.75 cm
```

The jumps at 4.5 s and 5.9 s are ArduPilot's EKF aligning its yaw to the compass on the
ground ("EKF3 IMU0 MAG0 initial yaw alignment complete"); the one at 49.0 s, 3 s after
take-off, is its in-flight yaw alignment. A gyro alone can never see these corrections.

### Optional hardware version (no purchase needed)

Install the free *phyphox* app (RWTH Aachen University) on your phone, record "Gyroscope
(rotation rate)" while you turn the phone 90° flat on a table and back, export the CSV,
and integrate the z rate with `rotlib.q_integrate`. How close to 90° do you get, and how
much does the angle drift while the phone lies still?
