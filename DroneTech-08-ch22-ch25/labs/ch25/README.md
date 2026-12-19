# Chapter 25 labs — Flight Controller Hardware and Autopilot Ecosystems

This chapter sets RD-2 up on a Pixhawk 6C-class flight controller, twice: on ArduCopter 4.7
and on PX4 v1.18. One table of decisions writes both autopilots' parameter files; the labs load
them into ArduCopter SITL (with Chapter 23's RD-2 frame file) and PX4's simulator-in-hardware
(SIH, with RD-2's mass, inertia, arm, thrust and motor lag), read every parameter back, fly the
same survey square, then cut the radio, the ground station, the battery and the GNSS and shrink
the geofence in flight. A log tool reads both autopilots' logs, and a small simulation shows
why the six-position accelerometer calibration fits a sphere.

## What is where

| File | What it does |
|---|---|
| `config/rd2_config.py` | Lab 25.1, Section 25.7: the 22 `DECISIONS` (what, ArduPilot names, PX4 names, requirement) and `write_files()`, which writes `rd2_ardupilot.parm` (48 parameters) and `rd2_px4.params` (56). `ap_params(sitl_only=True)` and `px4_params(sitl_only=True)` keep the ones that make sense in a simulator (34 and 52; the frame row goes to ArduPilot's SITL only, since PX4's SIH brings its own airframe, a fix from Lab 39.3). `ap_params(eco=True)` adds the later change order ECO-44 (Ch 44, R312) and is written as `rd2_ardupilot_release.parm`, the file to fly; the labs keep the table they were written with. |
| `sitl/sitl.py` | `ArduPilotSITL` and `PX4SIH`: start each simulator in its own folder under `tools/sitl/run-ch25`, at five times real time, in its own process group; load parameters; upload the mission (take-off, a 200 m survey square at 30 m, return); arm; inject faults (`rc`, `gcs`, `battery`, `gps`, `fence`); `record` (what a ground station sees) and `dump_params` (the full read-back). |
| `sitl/failsafe_lab.py` | Labs 25.1 and 25.2, Sections 25.6 and 25.7: the scenarios `base`, `rc`, `gcs`, `battery21`, `battery12`, `gps`, `fence`, `fence0`; `summary` (reaction times, landing point, battery left) and `audit` (parameter read-back after the `base` run). |
| `logs/logtool.py` | Lab 25.3, Section 25.8: reads DataFlash `.BIN` (pymavlink's DFReader) and ULog `.ulg` (pyulog); inventory (size, rate, message types), events (modes, errors, failsafe flags) and the first-review series. |
| `calib/calib_lab.py` | Lab 25.4, Section 25.4: a simulated ICM-42688-P calibrated by the axis method and by the sphere fit (Gauss–Newton), 200 trials for each tilt from 0 to 10°. |
| `check_tools.py` | Section 25.9: 9 checks against ArduCopter 4.7 and PX4 v1.18 (names, applied values), closed forms (thrust curve, CRSF), the calibration, two independent log parsers and the radio-loss return. |
| `results/` | What the programs write; the figures (`figures/src/ch25/make_ch25.py`) read these files. |

The autopilots' own logs are written to `tools/sitl/run-ch25/logs/` (`ap_<scenario>.bin`,
`px4_<scenario>.ulg`, about 480 MB for all 16) and are not kept in git: run Lab 25.2 again to
make them. `results/log_*.npz` keeps the series the figures need.

## Running

From the book's folder. Labs 25.1 to 25.3 and the checks use the SITL environment
(Chapter 3's builds linked into `tools/sitl`, and `tools/sitl/venv`, as Appendix I shows: pymavlink 2.4.50, pyulog 1.4.0, NumPy) and the simulators built there
(ArduCopter for SITL; PX4 as `px4_sitl_sih`). Lab 25.4 and the figures use the book's main
environment (`tools/venv`).

```bash
python labs/ch25/config/rd2_config.py                            # seconds: writes the files
tools/sitl/venv/bin/python labs/ch25/sitl/failsafe_lab.py ap px4 base   # about 2 minutes
tools/sitl/venv/bin/python labs/ch25/sitl/failsafe_lab.py ap px4        # all 16, about 12 min
tools/sitl/venv/bin/python labs/ch25/logs/logtool.py              # about half a minute
tools/sitl/venv/bin/python labs/ch25/check_tools.py              # must print 9 of 9 pass
tools/venv/bin/python labs/ch25/calib/calib_lab.py               # seconds
```

Each simulator run takes about 45 seconds of wall time. Name one autopilot or a few scenarios
to rerun only those (`failsafe_lab.py px4 rc gps`); `results/failsafe.json` keeps the others.
Check 9 needs the `rc` runs of Lab 25.2 and the output of Lab 25.3.

`sitl.py` deletes PX4's `parameters.bson`, `parameters_backup.bson` and `dataman` before every
PX4 start: `dataman` keeps the previous mission and how far it got, and with it PX4 reports
"Mission finished" at once. The labs stop only the processes they started.

## What is measured, what is assumed, what is simulated

* **From the hardware's sources:** the Pixhawk 6C's processors, sensors, FRAM, mass and size
  (Holybro's specification, ArduPilot's `Pixhawk6C/hwdef.dat` and PX4's
  `boards/px4/fmu-v6c`), its power-module scales 18.18 V/V and 36.36 A/V, 447 ArduPilot and
  119 PX4 board directories.
* **From ArduCopter 4.7's source:** `SCHED_LOOP_RATE` 400, `INS_GYRO_RATE` 2 kHz on H7, the
  mode-switch bands (`RC_Channel::read_6pos_switch`), the CRSF scaling
  (`AP_RCProtocol_CRSF`), the battery-reset behaviour (`AP_BattMonitor::reset_remaining`),
  the BLHeli parameters (`AP_BLHeli.cpp`, not built into SITL).
* **From PX4 v1.18's source:** the failsafe defaults and options (`COM_FAIL_ACT_T` 5 s,
  `COM_LOW_BAT_ACT`, `COM_DLL_EXCEPT`, `BAT_*_THR`), the per-port parameter templates
  (`MAV_${i}_CONFIG`, `SER_{tag}_BAUD`), `FAILURE_UNIT_SENSOR_GPS` = 4 for the GNSS failure.
* **From earlier chapters:** RD-2's mass, inertia, arm, thrust limit 9.94 N per rotor and motor
  lag 86 ms (Chapter 20); the ArduCopter frame file and thrust curve (Chapter 23, `MOT_THST_EXPO`
  and `THR_MDL_FAC` 0.07); drag k = 0.0306 kg/m (Chapter 4); the Delhi field 48.7 µT, dip 45.2°
  (Chapter 18); the 8.4 Ah battery (Chapter 12).
* **ASSUMED:** the accelerometer's errors in Lab 25.4 (offsets 0.12, −0.08, 0.25 m/s²; scales
  1.012, 0.991, 1.005; noise 70 µg/√Hz, 2,000 samples per position); RD-2's current on the way
  home, 20 A (Worked example 25.10); the 8 m/s wind; the fence reaction 0.5 s and braking
  2.5 m/s² (Worked example 25.11); the survey square, its height and the home position.
* **SIMULATED:** every flight. ArduPilot SITL holds the battery voltage at 16.8 V (only the
  current and the charge count change); PX4 SIH's battery has a voltage and a charge but no
  current. Battery faults are injected by resetting the charge (ArduPilot) or by letting PX4's
  battery simulator drain fast to a floor; the GNSS fault turns the GNSS off; the fence fault
  sets a 250 m radius in flight. The ArduPilot battery-reset quirk is a property of the test
  tool, not of a real flight, where the charge falls through each level. PX4's default rate
  gains were not tuned for RD-2 (roll tracking 1.7° rms against ArduPilot's 0.18°).

## With the real drone

* **R142:** check which IMUs the purchased board carries and the heater's effect on its
  compass; mount the whole board on four grommets.
* **R143:** load `rd2_ardupilot.parm` (settings only, never another drone's calibrations), then
  run the read-back audit: 0 absent and 0 different.
* **R144, R145:** test radio and GCS loss in the field, at a safe height, before relying on
  them; rerun all of Lab 25.2 after any firmware or parameter change.
* **R146:** fence 470 m and 115 m; check ArduPilot missions against the fence before take-off.
* **R147:** keep every log and read the one-page review (`logtool.py` works on any `.BIN` or
  `.ulg`) after every flight.
* **R148:** calibrate the power module against a multimeter and a charger (within 2 %),
  compassmot after any change to the mast or the power wiring, and check the receiver's
  "no pulses" failsafe with the transmitter off.
