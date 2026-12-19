# Chapter 22 labs — State Estimation and Sensor Fusion

This chapter builds RD-2's state estimator from the ground up. It flies RD-2 through a 75 s
mission in Chapter 20's simulator and records what its sensors would measure (IMU, barometer,
compass, GNSS, LiDAR) with realistic noise, biases, drifts and delays. On that log it estimates
the attitude five ways (Lab 22.1), the height with Kalman filters (Lab 22.2), and everything with
a 15-state error-state EKF (Lab 22.3). The same EKF is then run on a real ArduPilot SITL flight
log with a 15 m GPS glitch and compared with ArduPilot's own EKF3.

## What is where

| File | What it does |
|---|---|
| `est.py` | Shared numbers: RD-2's sensor models (rates, noise densities, biases, drifts, the 120 ms GNSS delay, the antenna lever arm), the Delhi magnetic field read from ArduPilot's `AP_Declination` tables, EKF3 and EKF2 default parameters, and small rotation helpers. |
| `flightlog/make_log.py` | Flies RD-2 (Chapter 20's `quadsim`, 400 Hz cascade, minimum-jerk waypoint legs, 5 m/s gusty wind) and writes `results/flightlog.npz`: truth plus every sensor stream. Run this first. |
| `attitude/attitude.py` | Section 22.2 and **Lab 22.1**: accelerometer tilt, tilt-compensated compass heading, gyro-only, accelerometer + compass, complementary (with a τ sweep), Mahony and Madgwick filters. |
| `kalman/kalman.py` | Sections 22.1 and 22.3 and **Lab 22.2**: inverse-variance fusion, the scalar Kalman filter (constant and random walk), and RD-2's height filter with and without a barometer-drift state and with the LiDAR; a third-order complementary filter for comparison. |
| `ekf/ekf_nav.py` | Sections 22.4–22.7 and **Lab 22.3**: 15-state error-state EKF with lever arm, separate GNSS position/velocity gating, delayed fusion horizon and output predictor. Scenarios: `nominal`, `nodelay`, `slip`, `outage`, `glitch`, `glitch_nogate`; `--sitl` runs it on the SITL log. |
| `sitl/sitl_log.py` | Flies ArduCopter SITL (Chapter 3) around a 20 m square at 10 m with a 15 m GPS glitch, logs IMU at full rate, and converts the `.BIN` log to `results/sitl_log.npz`. |
| `ins/deadreck.py` | Section 22.5: strapdown integration, the drift law, the bench test (IMU still on a table at Delhi), dead reckoning of the real trajectory, and the IMU-grade table. |
| `ukf/ukf_demo.py` | Section 22.4: range and bearing through a nonlinearity: Monte Carlo, linearisation and the unscented transform. |
| `timing/delay.py` | Section 22.7: sweeps the GNSS delay the EKF assumes (0–250 ms) and compares velocity innovations with and without a timestamp slip. |
| `check_tools.py` | Section 22.9: checks the book's functions against SciPy, finite differences and exact answers (11 checks). |
| `results/` | What the programs write; the book's figures read these files. |

## Running

From the book's folder, in the `~/dt-venv` environment of Chapter 3 (NumPy, SciPy; pymavlink for
the SITL part):

```bash
python labs/ch22/flightlog/make_log.py      # the flight log, about 35 s
python labs/ch22/check_tools.py             # must print 11 of 11 checks pass
python labs/ch22/attitude/attitude.py       # Lab 22.1
python labs/ch22/kalman/kalman.py           # Lab 22.2
python labs/ch22/ekf/ekf_nav.py             # Lab 22.3, all six scenarios (or one: nominal)
python labs/ch22/sitl/sitl_log.py           # SITL flight with a GPS glitch, about 3 minutes
python labs/ch22/ekf/ekf_nav.py --sitl      # the book's EKF on the SITL log, against EKF3
python labs/ch22/ins/deadreck.py
python labs/ch22/ukf/ukf_demo.py
python labs/ch22/timing/delay.py            # nine EKF runs, several minutes
```

`check_tools.py` stands alone; every other program reads `results/flightlog.npz`, so run `make_log.py` first. `sitl_log.py` starts
ArduCopter SITL in its own folder (`tools/sitl/run-ch22`), stops only its own process group, and
deletes only its own old logs.

## What is measured, what is assumed, what is simulated

* **Datasheet values:** gyro noise density 0.0028 °/s/√Hz and accelerometer 70 µg/√Hz
  (ICM-42688-P class, Chapter 18); LiDAR 3 cm, 0.1–12 m (TFmini-S class); barometer white noise
  0.15 m (MS5611 class).
* **From ArduPilot's source (`tools/sitl/ardupilot`):** Delhi field 0.4873 G, declination 1.267° E,
  inclination 45.22° (`AP_Declination/tables.cpp`); EKF3 copter defaults (24 states; noises
  0.3 / 0.5 / 0.5 / 2.0 / 0.05 and process noises 0.015 / 0.35 / 1e-3 / 2e-2; gates 500 / 300;
  `GLITCH_RAD` 25 m; `HGT_DELAY` 60 ms; `TAU_OUTPUT` 25 cs; 12 ms prediction target); u-blox lag
  0.12 s for M8–F9 (`AP_GPS_UBLOX.cpp`); `XKF4` `SV/SP/SH/SM` are square roots of test ratios
  (`AP_NavEKF3_Outputs.cpp`); EKF failsafe logic (`ArduCopter/ekf_check.cpp`); GSF yaw with 5
  models; Copter 4.7 renamed `WPNAV_SPEED` / `WPNAV_ACCEL` to `WP_SPD` (m/s) / `WP_ACC`
  (2.5 m/s²).
* **From PX4's source (`tools/sitl/PX4-Autopilot`, v1.18):** EKF2 error-state formulation
  (24 error states incl. terrain); noises 0.015 / 0.35 / 0.001 / 0.003 / 3.5 / 0.5 / 0.3 / 0.05;
  gates 5 / 5 / 3 / 2.6; `EKF2_PREDICT_US` 10 ms; delays OF 20 ms, RNG 5 ms, buffer 200 ms;
  `EKF2_NOAID_TOUT` 5 s; GNSS delay now `SENS_GPS0_DELAY` 110 ms (migrated from
  `EKF2_GPS_DELAY` in March 2026); antenna offset `SENS_GPS0_OFFX/Y/Z`.
* **ASSUMED (typical of a small drone):** gyro vibration 0.5 °/s, accelerometer vibration
  0.4 m/s²; raw biases gyro (0.40, −0.30, 0.20) °/s, accelerometer (0.08, −0.06, 0.10) m/s², with
  slow random walks; barometer drift 0.3 m with a 30 s time constant; GNSS position error 0.6 m
  horizontal (1.2 m vertical) wandering with a 30 s time constant plus 0.1 m white, velocity
  0.08 m/s, delay 120 ms, 10 Hz; compass noise 0.003 G and leftover offsets ≤ 0.005 G; antenna
  0.165 m above and 0.030 m behind the IMU; the IMU-grade bias figures in `deadreck.py`; the
  5 m geofence margin.
* **SIMULATED:** the flight itself (Chapter 20's model, 5 m/s gusts from 270°, seed 3) and every
  sensor reading in `flightlog.npz` (seed 22). The SITL log is from ArduCopter's own simulator,
  with its noise settings raised (`SIM_ACC1_RND` 0.5, `SIM_GYR1_RND` 0.5, `SIM_BARO_RND` 0.2,
  `SIM_MAG_RND` 3) and GPS at 10 Hz; SITL's GPS has no horizontal noise.

## With the real drone

* **Estimator settings (ArduCopter):** `AHRS_EKF_TYPE` 3, `EK3_IMU_MASK` 3 (both IMUs),
  `EK3_SRC1_POSXY` 3, `VELXY` 3, `POSZ` 1, `VELZ` 3, `YAW` 1; `GPS1_DELAY_MS` 0;
  `GPS1_POS_X/Y/Z` measured on the built drone (design −0.030, 0, −0.165 m); `GND_EFFECT_COMP` 1;
  `EK3_RNG_USE_HGT` 70; `FS_EKF_THRESH` 0.8, `FS_EKF_ACTION` 1 (R123–R128).
* **Real delay:** log `IMU` at full rate (`IMU_FAST`, bit 18 of `LOG_BITMASK`) and `GPS` during
  sharp starts and stops; shift the GNSS velocity against the integrated acceleration until they
  match best (R124).
* **Real logs:** read `XKF1`–`XKF5` with pymavlink's `DFReader` as `sitl_log.py` does, and feed
  `IMU`, `GPS`, `BARO` and `MAG` to `ekf_nav.py`'s `run` in place of the simulated log; compare
  its estimate and test ratios with EKF3's.
* **Glitch test before each firmware update:** `sitl_log.py` + `ekf_nav.py --sitl` (R126).
