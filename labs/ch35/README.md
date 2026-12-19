# Chapter 35 labs: cameras, gimbals and payload engineering

These labs give RD-2 its eyes and test what they cost. Lab 35.1 measures a simulated
sensor by photon transfer, chooses survey exposures and measures what a rolling shutter
does to a moving drone's picture. Lab 35.2 plans a mapping survey, flies it in ArduCopter
SITL with distance triggering, measures the photos' spacing, overlap and geotag error, and
encodes a nadir video with x264 and x265 for RD-2's radio link. Lab 35.3 flies RD-2's model
in turbulent wind and compares four ways of holding a camera. Lab 35.4 computes what a
thermal camera reads off a solar module and plans an inspection to IEC TS 62446-3. Lab 35.5
downloads two real Sentinel-2 scenes of farmland near Ludhiana, checks their scaling against
physics and maps NDVI. Lab 35.6 sprays a field with ArduPilot's sprayer in SITL four ways
and maps the dose, then drops a box. Lab 35.7 fits the chosen SIYI ZT6 to RD-2 and works out
everything it changes. `check_tools.py` checks the numbers the text uses against
`sources/web-facts.md` and against the labs (88 checks).

## Software

| What | Where |
|---|---|
| ArduCopter 4.7.3 SITL (git d9c5097) | `tools/sitl/ardupilot` (Chapter 23) |
| Python 3.13, NumPy 2.5.5, SciPy 1.18.1, Shapely 2.2.0, pymavlink 2.4.50 | `tools/sitl/venv` |
| rasterio 1.5.2, requests 2.34.2 (Lab 35.5's download), Matplotlib (Lab 35.7's layout) | `tools/venv` (rasterio added for this chapter: `tools/venv/bin/pip install rasterio`) |
| ffmpeg 7.1 with libx264 and libx265 | the system's (Debian 13) |

None of `tools/` is in git. Every simulator and encoder runs under `nice -n 15`, the encoder
on two threads. Run files, flight logs and video files go to `tools/sitl/run-ch35` (not in
git, about 230 MB; delete it to save space). `sim35.py` adds camera feedback, servo outputs
and the camera and sprayer mission commands to Chapter 34's helper.

## Run (from the book's root folder; `P=tools/sitl/venv/bin/python`, `V=tools/venv/bin/python`)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 35.1 | `$P labs/ch35/sensor_lab.py` | seconds | `results/sensor.json`, `sensor.npz` |
| 35.2 | `$P labs/ch35/survey_lab.py` | 15 min | `results/survey.json`, `survey.npz`, `plans/survey_map.plan` |
| 35.3 | `$P labs/ch35/gimbal_lab.py` | 30 s | `results/gimbal.json`, `gimbal.npz` |
| 35.4 | `$P labs/ch35/thermal_lab.py` | seconds | `results/thermal.json`, `thermal.npz` |
| 35.5 | `$V labs/ch35/ndvi_data.py` (once, needs the internet), then `$P labs/ch35/ndvi_lab.py` | 1 min + seconds | `data/s2_ludhiana.npz`; `results/ndvi.json`, `ndvi.npz` |
| 35.6 | `$P labs/ch35/spray_lab.py` | 12 min | `results/spray.json`, `spray.npz` |
| 35.7 | `$V labs/ch35/integrate.py` | seconds | `results/integrate.json` |
| checks | `$P labs/ch35/check_tools.py` | 1 s | prints 88 checks |

Lab 35.2's plan is checked by Chapter 34's `labs/ch34/rd2_precheck.py` before it is flown.
Lab 35.3 reuses Chapter 20's quadrotor model and Chapter 31's Dryden wind; Lab 35.7 reuses
Chapter 10's layout and Chapter 14's power model. Values marked ASSUMED in the files (the
ZT6's 12 µm pixel pitch and 10 ms bolometer time constant, the shutter lag, the sprayer's
pump and swath, the gimbal's inertia and loop, the magnet of the yaw motor) are not
published anywhere we could find; change them when you have the real numbers.

## Data

`data/s2_ludhiana.npz` holds 4 km × 4 km windows (10 m pixels; blue, green, red, near
infrared and the scene classification) of two Sentinel-2 L2A scenes,
`S2C_43REQ_20250302_0_L2A` and `S2C_43REQ_20250521_0_L2A`, read from the public archive on
Amazon's cloud through the Earth Search catalogue (earth-search.aws.element84.com).
Contains modified Copernicus Sentinel data 2025. The catalogue gives a scale of 0.0001 and
an offset of −0.1 for these scenes, but the files carry no offset; Lab 35.5 shows that
applying it makes most blue and red reflectances negative, and uses DN / 10,000.

## Files

| File | What it is |
|---|---|
| `payload.py` | The ZT6's numbers (SIYI's specification and the ASSUMED ones), RD-2's, the IEC limits and the Mid-360's; `gsd()`, `footprint()`, `fov()`, `max_height_for_gsd()` |
| `sim35.py` | SITL helper: camera feedback and servo outputs recorded, `mission()` with trigger, sprayer, ROI and speed commands, `fly_mission()` |
| `sensor_lab.py` ... `integrate.py` | Labs 35.1 to 35.7 |
| `ndvi_data.py` | Lab 35.5's download: STAC record, windowed reads of the cloud-optimised files |
| `check_tools.py` | Section 35.8: the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web, with its source and quotation |

## Results on the book's server (Intel Xeon 2.2 GHz)

| Lab | Result |
|---|---|
| 35.1 | Gain 0.249 DN/e (true 0.25), read noise 2.75 e, full well 8,785 e, 70.1 dB; EV 15/12/9 at f/2.8: 1/4,180, 1/522, 1/65 s (blur at 5 m/s 0.10, 0.81, 6.5 px); rolling shutter 30 ms: stretch 12.7 px at 5 m/s, yaw lean 30 px, wobble 3.7 px (0.13 px isolated) |
| 35.2 | Plan: GSD 1.18 cm, trigger 5.11 m, 13 lines, 628 s, precheck PASS; SITL: 599 photos (23 wasted) with the trigger always on, 597 (1 wasted) switched per line; overlap ≥ 13 photos with the gimbal, ≥ 7 fixed; geotags 0.39 m mean at the trigger, 0.11 m with the mean lag removed; video at 2 Mbit/s: x264 33.3 dB, x265 36.3 dB, I-frame 176 kB (157 ms on 9 Mbit/s), intra refresh 24 kB (21 ms) |
| 35.3 | Pitch RMS: fixed 3.55°, servo 0.059°, brushless 0.0012°, 3 mm unbalanced 0.0012° with torque 4.94 instead of 1.26 mN·m |
| 35.4 | Glass at 45 °C reads 38.2 °C at ε = 1; hot cell (+15 K) 14.4 K at 25 m, hot point (+30 K, 30 mm) 4.7 K; 2.2 px smear at 5 m/s (cell 13.0 K); 1 MW at 2 m/s 18.5 min |
| 35.5 | Offset check: 98 % of blue pixels negative with the catalogue's offset; NDVI median 0.49 (2 March), 0.51 (21 May); 40.5 % of 1,600 ha fell by more than 0.3; mixed pixels 23 / 42 / 81 % at 10 / 20 / 60 m |
| 35.6 | 25 L/ha target: constant pump CV 50 %, 12.3 L; speed-scaled 23 %, 10.2 L; off in turns 0.08 L outside; 5 m run-out 95 % within ±20 %; 1 kg box from 30 m: 154 J free, 18 J with a parachute |
| 35.7 | ZT6: 1,901.6 g, 27.2 min; battery 17.4 mm forward; 220 mm legs with feet on a 177 mm radius; props at 25.3° up; 3 % of hover power; compass up to 1.7° |
| checks | 88 of 88 pass |
