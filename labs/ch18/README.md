# Chapter 18 labs — Sensors for Drones

Lab 18.1 is the Allan-variance lab. A simulated ICM-42688-P-class IMU sits still for 3 hours
at 100 Hz. Its noise is built from the three terms of Section 18.2: white noise at the
datasheet density, bias instability (flicker noise) and rate random walk, with assumed sizes.
The program computes the overlapping Allan deviation with code written for the book, checks it
against the `allantools` library, and reads the three noise numbers back off the curve in two
ways: by hand, the way a datasheet engineer does, and by fitting the whole curve. Because the
true values are known, you can see how good each method is. Record 1 to 3 hours of your phone's
gyroscope with phyphox and the same program measures your phone.

Lab 18.2 is compass calibration. Part 1 builds a compass reading with hard-iron and soft-iron
errors (Delhi's real field, from ArduPilot's own tables). It then fits a sphere (Chapter 4), a
general ellipsoid by linear least squares, and the same ellipsoid by nonlinear least squares, and
shows the heading error that each fit leaves. Part 2 runs the real ArduCopter calibrator in
SITL with the "calibration" vehicle model. The model turns the simulated drone through its
poses while ArduPilot fits the same ellipsoid. The book's fit of the same raw readings is then
compared with ArduPilot's answer and with the truth.

Smaller programs work out the numbers in the worked examples: the motion inside a MEMS die,
six-position and temperature calibration, aliasing and clipping, barometric height, pitot
airspeed, range sensors, stereo depth, radar, and voting between three IMUs.

The Python programs run in the `~/dt-venv` environment from Chapter 3, from the book's folder,
e.g. `python3 labs/ch18/allan/allan.py`. Each writes its results to `labs/ch18/results/`.
The chapter's figures are drawn from those files.

## Tools (once, about 1 minute)

```bash
pip install allantools==2024.6      # only to check the book's own Allan code
```

Lab 18.2, part 2 needs the ArduPilot SITL build from Chapter 3 and pymavlink (Chapter 17). It
also reuses `labs/ch04/lsq/earth_field.py`, the book's copy of ArduPilot's field tables.

## Run order

1. `python3 labs/ch18/allan/allan.py` is Lab 18.1 (about 15 s). It writes
   `results/allan.txt`, `allan_gyro.csv` and `allan_accel.csv`. With a phone recording:
   `python3 labs/ch18/allan/allan.py --phone gyro.csv` (phyphox "Gyroscope" export, phone flat
   on a table that nobody touches, 1 hour or more).
2. `python3 labs/ch18/mag/ellipsoid.py` is Lab 18.2, part 1. It writes
   `results/mag_ellipsoid.txt` and `mag_dance.csv`.
3. `python3 labs/ch18/mag/sitl_magcal.py` is Lab 18.2, part 2 (about 2 minutes). It starts
   ArduCopter SITL with `--model calibration` at the Delhi home in `tools/sitl/run-ch18`. It
   sets the simulated compass errors and starts the calibration with
   `MAV_CMD_DO_START_MAG_CAL`, as Mission Planner does. It records the raw compass readings until
   `MAG_CAL_REPORT` arrives, then stops SITL. The files it writes are
   `results/sitl_mag_raw.csv` and `sitl_mag_report.txt`.
4. `python3 labs/ch18/mag/ellipsoid.py --sitl` fits the SITL readings with the book's code and
   compares the answer with ArduPilot's: `results/mag_sitl_compare.txt`.
5. Phone version of Lab 18.2: record the phyphox "Magnetometer" while turning the phone slowly
   through every direction for a minute, away from steel. Then run
   `python3 labs/ch18/mag/ellipsoid.py --phone mag.csv`.
6. The worked-example programs, any order:

| Program | Worked example | Result file |
|---|---|---|
| `mems/mems.py` | 18.1, 18.2: motion of a proof mass, Coriolis force | `mems.txt` |
| `calib/calib.py` | 18.5, 18.6: six-position and temperature calibration | `calib.txt`, `tempcal.csv` |
| `vib/alias.py` | 18.7, 18.8: aliasing of RD-2's vibration, clipping | `alias.txt`, `alias_*.csv` |
| `baro/baro.py` | 18.11: MS5611 resolution, wind, weather, hot day | `baro.txt` |
| `airspeed/airspeed.py` | 18.12: MS4525DO counts, resolution, offset | `airspeed.txt` |
| `range/rangers.py` | 18.13–18.15: sonar, ToF, LiDAR, flow, stereo, radar | `rangers.txt` |
| `redundancy/vote.py` | 18.16: two or three IMUs, median voting | `vote.txt`, `vote.csv` |

## Files

| File | What it is |
|---|---|
| `sensors.py` | Datasheet numbers used everywhere (ICM-42688-P, BMI088, MS5611, MS4525DO, VL53L1X, HC-SR04, TFmini-S), the assumed noise terms, the Delhi home |
| `model/imu_model.py` | White noise, flicker noise (bias instability) and random walk generators |
| `allan/allan.py` | Overlapping Allan deviation, read-off and whole-curve fit, phone mode |
| `mag/ellipsoid.py` | Sphere, algebraic and geometric ellipsoid fits; heading error; motor current; SITL comparison; phone mode |
| `mag/sitl_magcal.py` | Runs ArduPilot's compass calibration in SITL and records it |

## Numbers marked ASSUMED

Bias instability and rate random walk of the IMU, the hard- and soft-iron errors, the
motor-current coefficient, the temperature coefficients, and the vibration amplitudes are
assumed. They are typical sizes, chosen so the labs show real effects. They are not measured
on a particular part. Every datasheet number is in `sensors.py` with its source.
