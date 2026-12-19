# Chapter 38 labs: drone applications and mission engineering

These labs plan and check five real kinds of mission, each from a requirement to a measured
number. Lab 38.1 plans a spraying job on an irregular 0.79 ha field for Chapter 35's 10 L
drone: line direction, the edge buffer from the GNSS accuracy (as the 2021 SOP asks), tank
loads with a resume point, a working day, packs and chargers, and a cost per acre. Lab 38.2
maps a synthetic village (`village.py`: houses, trees, a road, fields, a stockpile, ground
control and check points) from end to end: flight plan, 176 rendered photos, SIFT, matching,
RANSAC, tracks, a bundle adjustment written in NumPy (Levenberg-Marquardt with the Schur
complement), five ways of tying the map to the Earth, DSM, DTM, orthomosaic, tree heights
and the stockpile's volume. Lab 38.3 sizes inspections: cracks, a tower, a solar plant, the
standoff. Lab 38.4 turns RD-3Q (Chapter 37) into a delivery drone and sizes a district hub.
Lab 38.5 plans a search with Koopman's theory. `check_tools.py` checks the numbers the text
uses against `sources/web-facts.md` and against the labs (106 checks).

## Software

| What | Where |
|---|---|
| Python 3.13, NumPy, SciPy, OpenCV 5.1, Shapely | `tools/sitl/venv` (Labs 38.1, 38.2) |
| NumPy, SciPy, Matplotlib | `tools/venv` (Labs 38.3 to 38.5, the figures, the checks) |

None of `tools/` is in git. Lab 38.2 keeps the village (`site_38.npz`, `shade.npy`) and its
photos in `tools/cache/ch38` (about 70 MB; delete it to save space, it is rebuilt in about
six minutes). Run Lab 38.2 under `nice` on a shared computer: it uses two cores.

## Run (from the book's root folder; `P=tools/sitl/venv/bin/python`, `V=tools/venv/bin/python`)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 38.1 | `$P labs/ch38/spray_mission.py` | 5 s | `results/spray.json`, `spray.npz` |
| 38.2 | `nice -n 15 $P labs/ch38/mapping_lab.py` | 15 min (first), 9 min | `results/mapping.json`, `mapping.npz` |
| 38.3 | `$V labs/ch38/inspect_lab.py` | 1 s | `results/inspect.json` |
| 38.4 | `$V labs/ch38/delivery_lab.py` (after Lab 37.2) | 2 s | `results/delivery.json`, `delivery.npz` |
| 38.5 | `$V labs/ch38/sar_lab.py` | 3 s | `results/sar.json`, `sar.npz` |
| checks | `$V labs/ch38/check_tools.py` | 1 s | prints 106 checks |

Values marked ASSUMED (the sprayer's masses, turn and refill times, receiver accuracies,
battery and charger, the day's overheads and all the money; the village's GNSS bias and
noise, marker-click error and lens error; crack, orbit and standoff rules; the delivery
bay, payload box, hub distances, ground time and road speed; the search's detection curve,
person size, POA and canopy) are marked where they are set; change them when you have real
numbers.

## Files

| File | What it is |
|---|---|
| `village.py` | The synthetic village: heights, colours, shading, GCPs and check points, and the camera renderer |
| `spray_mission.py` | Lab 38.1 |
| `mapping_lab.py` | Lab 38.2: plan, photos, SfM, bundle adjustment, products |
| `inspect_lab.py`, `delivery_lab.py`, `sar_lab.py` | Labs 38.3 to 38.5 |
| `check_tools.py` | Section 38.10: the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web, with its quotation |
