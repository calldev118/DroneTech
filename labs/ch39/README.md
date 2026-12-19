# Chapter 39 labs: integration, bench testing and test equipment

Run from the book's folder. All but Lab 39.3 take seconds and use `tools/venv`.

| Lab | Command | What it does |
|---|---|---|
| 39.1 | `tools/venv/bin/python labs/ch39/harness_lab.py` | integration order (graphlib), harness drops at 5 A / hover / 40 A, 2-wire vs 4-wire, bad joints |
| 39.2 | `tools/venv/bin/python labs/ch39/smoke_lab.py` | first power-up through a 21 W or 55 W bulb, or a current-limited supply; shorts, reversed battery |
| 39.3 | `nice -n 15 tools/sitl/venv/bin/python labs/ch39/bench_sitl.py` | ArduCopter SITL as the bench board: cross-check the design log, load and read back, wrong power module, motor test, RC failsafe, frame A/B flight (about 8 min) |
| 39.4 | `tools/venv/bin/python labs/ch39/first_hover.py` | Chapter 20's simulator: first hovers with build mistakes (about 30 s) |
| 39.5 | `nice -n 10 tools/venv/bin/python labs/ch39/instruments_lab.py` | power-module calibration fit, load-cell calibration, scope probe ground lead (ngspice, `spice/probe.cir`) |
| 39.6 | `tools/venv/bin/python labs/ch39/vibe_lab.py` | tap test (and aliasing), tied-down spectrum, VIBE, ArduPilot notch, wrong pole count |
| 39.7 | `tools/venv/bin/python labs/ch39/thermal_tether.py` | BEC 2 soak stopped early (one vs two exponentials), tether snatch loads |

`bench_sitl.py --crosscheck` re-runs only step 1 from `results/ap_names.json`
(`--crosscheck before` stores it as the "before" list).

Then `tools/sitl/venv/bin/python labs/ch39/check_tools.py` (63 checks; it needs
`tools/sitl/venv` because it reads Lab 39.3's parser).

Results are in `results/`; `results/rd2_bench.parm` is the bench file to load after
`labs/ch25/config/rd2_ardupilot.parm`. Every outside fact is in `sources/web-facts.md`.
Synthetic "measurements" (meter readings, the tap record, the vibration record, the soak)
are labelled in each script with what was ASSUMED: replace them with your own readings.
