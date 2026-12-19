# Chapter 32 labs: computer vision and perception for RD-2

Everything runs on a laptop or the book's server without a camera or a drone. The
camera is simulated by `camera.py`: RD-2's downward navigation camera (Raspberry Pi
Global Shutter Camera, IMX296, with a 3.2 mm lens, ASSUMED) looking at a real aerial
photograph laid flat on the ground. Images, poses and the truth are all known, so every
error can be measured.

## Software

- `tools/sitl/venv` (Chapter 23) with OpenCV 5.1, NumPy 2.5, SciPy 1.18 and pymavlink.
  OpenCV 5 has ORB and SIFT in its main module; AKAZE has moved to the contrib modules.
- ArduCopter 4.7.3 SITL (Chapter 23) for Lab 32.5 only, started through
  `labs/ch31/sitl31.py` with Chapter 31's corrected frame file.
- Photographs used as ground: `images/ch32/ground-village.jpg` (orthophoto, CC BY-SA 4.0,
  10 cm per pixel ASSUMED) and `images/ch32/thar-ripples.jpg` (CC BY 4.0, ripples about
  15 cm apart ASSUMED; a 10.8 m × 4.1 m strip, mirrored wherever the camera sees beyond it). Calibration photos: `data/opencv-left/` (OpenCV's sample data,
  Apache License 2.0).

Every lab sets OpenCV to two threads. Run them with `nice -n 10` on a shared machine.

## Run order and times (book server, two threads)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 32.1 | `tools/sitl/venv/bin/python labs/ch32/calib_lab.py` | 20 s | `calib.json`, `calib_example.npz`, `calib_curves.npz` |
| 32.2 | `... labs/ch32/features_lab.py` | 3 s | `features.json`, `features_matches.npz`, `features_sweep.npz` |
| 32.3 | `... labs/ch32/vo_lab.py` | 5 min | `vo.json`, `vo_series.npz`, `flow_example.npz` |
| 32.4 | `... labs/ch32/markers_lab.py` | 40 s | `markers.json`, `markers_shots.npz` |
| 32.5 | `... labs/ch32/precland_lab.py` | 9 min (SITL in real time) | `precland.json`, `precland_series.npz` |
| 32.6 | `... labs/ch32/stereo_lab.py` | 1 s | `stereo.json`, `stereo_maps.npz` |
| checks | `... labs/ch32/check_tools.py` | 1 s | prints 42 checks |

Lab 32.2's textures are used by Labs 32.3 to 32.6 (`features_lab.textures()`), and
Lab 32.4's detector by Lab 32.5. `vo_lab.py flow` and `vo_lab.py faint` redo only the
flow-vector example or the contrast sweep. `precland_lab.py vision` flies one case only;
`precland_lab.py summary` recomputes the summary from the saved flights.

## Files

| File | What it is |
|---|---|
| `camera.py` | RD-2's camera model, frames (NED, FRD, OpenCV), ground renderer, ArUco pad |
| `calib_lab.py` | Lab 32.1: calibration of a real camera and of RD-2's (three view sets) |
| `features_lab.py` | Lab 32.2: ORB and SIFT, RANSAC homography, village against sand |
| `vo_lab.py` | Lab 32.3: visual odometry from a downward camera; camera-IMU time offset |
| `markers_lab.py` | Lab 32.4: ArUco detection and pose against height and marker size |
| `precland_lab.py` | Lab 32.5: precision landing in ArduCopter SITL through LANDING_TARGET |
| `stereo_lab.py` | Lab 32.6: stereo depth (SGBM) and an occupancy map |
| `check_tools.py` | Section 32.10: 42 checks against the sources and each other |
| `sources/` | excerpts from ArduPilot 4.7.3 and PX4 v1.18.0 with line numbers; web facts |
| `results/` | what the book got |

## Results the book got

- 32.1: OpenCV's 13 photos: RMS 0.195 px, fx 532.8 px. RD-2's camera: 20 tilted views
  over the whole image recover f within 0.01 % (edge error 1.0 px); square-on views give
  f 9.7 % low; views near the centre leave 40 px of error at the edges. All three have
  an RMS of 0.10 to 0.12 px.
- 32.2: ORB 14.5 ms, SIFT 122.5 ms per frame; both map the village within 0.4 px. The
  sand matches from 2 and 5 m, fails from 10 m up, and from 20 m RANSAC accepts a wrong
  answer with 33 "inliers" (1 correct).
- 32.3: 318 m at 30 m height: speed 0.15 m/s RMS and 0.54 m (0.17 %) with the attitude;
  without it 10 m/s RMS but only 2.4 m; attitude 40 ms late 8.0 m/s RMS, 0.48 m; the
  offset found again, 40 ms. The repeating sand is tracked from 10 to 40 m; at a tenth
  of its contrast, 173 tracks follow noise and RD-2 is 65 m out after 80 m (only 54 %
  of tracks agree, against 99.7 % on good ground).
- 32.4: 90 % detection up to 6, 10 and 20 m for 0.30, 0.50 and 0.75 m markers (about
  20 px across); the 0.50 m marker over the pad: 82.5 % at 0.75 m, 97.5 % at 1.0 m.
- 32.5: GNSS alone 1.87 m from the pad; vision 2 to 7 cm, in calm air and in 6 m/s wind;
  a 150 ms camera with PLND_LAG 0.02 wandered 30 cm on average at 10 to 6 m, up to 58 cm
  (9 cm, up to 32 cm, with 0.15).
- 32.6: 75 mm baseline: depth error 0.07 m at 3 m, 0.45 m at 12 m, 6.4 m at 25 m,
  following Z^2 dd / (f B) with dd 0.1 to 0.3 px.
