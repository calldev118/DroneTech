# Chapter 31 labs — Simulation, SITL/HITL and Digital Twins

These labs ask how far RD-2's simulations can be trusted, and then use them hard. Lab 31.1
checks ArduPilot SITL's model of RD-2 against Chapters 8, 14 and 20, and finds the frame
file's battery current wrong (Chapter 23 gave the motors' winding current). Lab 31.2 adds
wind and finds Chapter 20's Dryden gusts too small by sqrt(pi). Lab 31.3 is a Monte Carlo
study of where RD-2 comes down after losing GNSS, with a cheap model calibrated on 30 SITL
flights, and an explanation of why SITL drifts further than drag explains. Lab 31.4 turns
RD-2's requirements into a fault-injection test suite that writes JUnit for CI. Lab 31.5
works out what a hardware-in-the-loop link costs, and Lab 31.6 builds a small digital twin
that learns RD-2's drag and its battery's real capacity from the flight log.
`check_tools.py` checks the numbers the text uses against the source excerpts in
`sources/` and against the labs themselves (33 checks).

## Software

| What | Where |
|---|---|
| ArduCopter 4.7.3 SITL (git d9c5097) | `tools/sitl/ardupilot` (Chapter 23) |
| PX4 v1.18.0 (source only, for parameter names and documentation) | `tools/sitl/PX4-Autopilot` |
| Python 3, numpy 2.5.5, pymavlink 2.4.50, SciPy 1.18.1 | `tools/sitl/venv` (SciPy added for this chapter: `tools/sitl/venv/bin/pip install scipy`) |

None of `tools/` is in git. Every simulator runs under `nice -n 15`, one at a time, in its
own process group, at up to 10 times real speed, and is stopped when its test ends. Run
files and flight logs go to `tools/sitl/run-ch31` (not in git; delete it to save space,
up to about 110 MB for a long flight).

## Run order

| Step | Command (from the book's folder) | Time | Writes |
|---|---|---|---|
| Lab 31.1 model | `tools/sitl/venv/bin/python labs/ch31/model_lab.py` | 4 min | `results/model.json`, `model_series.npz` |
| Lab 31.2 wind | `tools/sitl/venv/bin/python labs/ch31/wind_lab.py` | 5 min | `results/wind.json`, `wind_series.npz` |
| Lab 31.3 Monte Carlo | `tools/sitl/venv/bin/python labs/ch31/montecarlo_lab.py` (`--cheap-only`: seconds) | 10 min | `results/montecarlo.json`, `.npz` |
| Lab 31.3 part 2 | `tools/sitl/venv/bin/python labs/ch31/noaid_lab.py` | 1 min | `results/noaid.json` |
| Lab 31.4 suite | `tools/sitl/venv/bin/python labs/ch31/suite.py` (`--ch25` for Chapter 25's parameters) | 3 min | `results/suite.json`, `suite.xml` |
| Lab 31.5 HITL | `tools/sitl/venv/bin/python labs/ch31/hitl_lab.py` | seconds | `results/hitl.json` |
| Lab 31.6 twin | `tools/sitl/venv/bin/python labs/ch31/twin_lab.py` (`--no-sitl`: part A only) | 8 min | `results/twin.json`, `twin_series.npz` |
| Checks | `tools/sitl/venv/bin/python labs/ch31/check_tools.py` | seconds | — |
| Figures | `tools/build.sh figures 31` | 1 min | `figures/out/ch31` |

Lab 31.6 reads Lab 31.1's flight, and Lab 31.3 uses Lab 31.2's Dryden driver, so run
them in this order the first time.

## What is where

| File | What it does |
|---|---|
| `sitl31.py` | Starts and flies one ArduCopter SITL from Python: lockstep, true state (`SIMSTATE`) next to the autopilot's estimate, status texts, servo outputs |
| `model/rd2_frame.py` | RD-2's SITL frame file, corrected (battery current 14.99 A, 8.4 Ah battery); Chapter 23's version on request |
| `model_lab.py` | Lab 31.1: hover power, lockstep speed and CPU, level-flight sweep, climb, endurance |
| `dryden.py` | Chapter 20's Dryden gusts with the sqrt(pi) correction, and the check that finds it |
| `wind_lab.py` | Lab 31.2: turbulence spectra; six position holds; Lab 20.1's hover with corrected gusts; `Driver` feeds a Dryden series into SITL's wind |
| `montecarlo_lab.py` | Lab 31.3: 30 SITL GNSS-loss flights, the cheap model, the calibration and 10,000 runs |
| `noaid_lab.py` | Lab 31.3 part 2: `EK3_NOAID_M_NSE` 10 and 50, calm and windy |
| `suite.py` | Lab 31.4: 15 requirement tests with fault injection, JSON and JUnit output |
| `ci/sitl-suite.yml` | The suite as a GitHub Actions job (an example: not active here) |
| `hitl_lab.py` | Lab 31.5: HITL message sizes, link loads and the phase margin left (Chapter 21's model) |
| `twin_lab.py` | Lab 31.6: drag twin, battery-capacity twin, three checking flights, ArduPilot's battery log |
| `check_tools.py` | 33 checks of the chapter's numbers |
| `sources/` | Excerpts with line numbers from ArduPilot 4.7.3 and PX4 v1.18.0, and the web sources of the opening story with their quotations |

## Earlier results this chapter corrects

Two model errors were found. The earlier chapters' files are left unchanged, so that their
results can be repeated exactly; use the corrected versions from now on.

1. **SITL frame file, battery current** (`labs/ch23/sitl/autotune_sitl.py`,
   `frame_json`): `refCurrent` 26.44 A was the four motors' winding current; the battery
   current is 14.99 A. SITL's RD-2 drew 1.76 times too much power. Affected: every
   battery number from Chapter 23's frame (Chapters 25, 28, 30); flight paths, attitudes
   and motor outputs are not affected. Lab 25.2's battery margins were pessimistic (safe
   side). Corrected: `model/rd2_frame.py`.
2. **Dryden gusts** (`labs/ch20/quadsim/wind.py`, `dryden_series`): one-sided spectrum fed
   with two-sided unit noise, so every gust was 1/sqrt(pi) = 0.564 of the standard's.
   Affected: Lab 20.1 (`lab201_fly.py`), Chapter 22's flight log (`flightlog/make_log.py`),
   Chapter 23's position loop (`position/pos_lab.py`) and Chapter 24's controller
   comparison (`acl.py`). Their comparisons between controllers stand (all met the same
   gusts); absolute errors in gusty air are about 1.8 times too small (Lab 20.1's hover:
   0.41 m rms became 0.78 m). Corrected: `dryden.py`.

And two parameter changes (R189): `WP_SPD_DN` 1.5 → 1.3 m/s, because a descent limit set
exactly at R32's 1.5 m/s was overshot to 1.6 m/s; and `PILOT_SPD_DN` 0 → 1.3 m/s, because
0 means "use `PILOT_SPD_UP`" (2.5 m/s), so a pilot could descend at 2.54 m/s in AltHold.
