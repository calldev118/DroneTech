# Chapter 44 labs: capstone projects

Run from the book's folder. Lab 44.1 needs `tools/venv` (NumPy) and takes about a
second; it imports Chapter 43's BOM and design-log reader and the RD-3 and RD-3Q
mass budgets of Chapters 36 and 37. Lab 44.2 needs `tools/sitl/venv` (pymavlink) and
the ArduCopter 4.7.3 SITL build of Chapter 23; it flies six missions at ten times real
time, a few minutes each, in `tools/sitl/run-ch44/` (not kept).

Set `DRONETECH_GUARD` to a script that waits while the machine is busy, and Lab 44.2
runs it before each flight (as the Chapter 31 to 41 labs do).

| Lab | Command | What it does |
|---|---|---|
| 44.1 | `tools/venv/bin/python labs/ch44/projects.py` | The nine capstone projects as data: goal, specifications, BOM (₹, g, source), milestones with hours and predecessors, acceptance tests with method and requirement. Costs each project (aircraft, kit, workshop items at first use), finds its longest chain of work, plans all nine for one person at 2 h a day, 6 days a week, with parts ordered early and without, plans four shorter paths, adds up the cash by week, checks that every chapter is used and traces the 60 tests to the design log. Also P1's hover sizing. Writes `results/projects.json` and `results/projects.md`. |
| 44.2 | `tools/sitl/venv/bin/python labs/ch44/acceptance.py` | P4's acceptance in SITL. Audits RD-2's failsafe parameters (Chapter 25's decision table and Chapter 39's bench file) against the design-log rows that set them, checks two plans with Chapter 34's pre-flight check, and flies the survey six times with ECO-44 applied: no fault (and a GCS silence), radio lost, battery low with SmartRTL and with RTL, a fence breach, GNSS lost. `--audit` does the audit and plans only and recomputes the derived numbers from the saved flights. Writes `results/acceptance.json` and `results/acceptance_series.npz`. |

Then `tools/venv/bin/python labs/ch44/check_tools.py` runs 91 checks against hand
calculations, the design log, Chapters 25, 29 and 43, and each other. Without the book's
source text (the companion files) 11 of them, which read the chapter, are skipped: 80 run.

Outside facts (the Pixhawk story) are in `sources/web-facts.md`, with the date read.

What is ASSUMED:
- Every price not taken from Chapter 43, and every part not specified in the design
  log (RD-1's frame, motors and packs, the rigs, the fleet quads, P6's cameras).
- Every milestone's hours, for a learner who has read the chapters it names, and
  every lead time (1 to 4 weeks).
- The figure of merit (0.50) and the drive efficiency (75 %) of RD-1's hover sizing.
- The 2 × GSD and 3 × GSD pass marks of test 7.7 (a common rule of thumb).

What Lab 44.2 cannot show: real radios, batteries, wind, compass and GNSS errors. It
tests the *logic* of the failsafes; P4's field tests test the drone.
