# Chapter 45 labs: frontiers and your career

Run from the book's folder with `tools/venv` (NumPy). No simulator is needed. Lab 45.2
imports Chapter 21's rig model (`labs/ch21/ctl.py`), and Lab 45.3 and the checks import
Chapter 44's projects (`labs/ch44/projects.py`) for the capstone paths and their cost.

| Lab | Command | What it does |
|---|---|---|
| 45.1 | `tools/venv/bin/python labs/ch45/frontiers.py` | The frontiers in numbers (about 10 s). Energy: RD-2's hover time at R1's 2,000 g with Li-ion (today's packs), LiPo, silicon-anode Li-ion and a hydrogen fuel cell; the energy-system mass for 10 to 120 minutes; when hydrogen becomes lighter; the tank fraction at which it only draws level. Disc loading: hover power per newton for RD-2, a helicopter, a multirotor air taxi, a tilt-rotor and a ducted-fan jet. UTM: strategic deconfliction of 10 to 400 flights an hour in a 10 km square, from one hub and between random points, with first-come-first-served delays. Radar: detection range against radar cross-section. Writes `results/frontiers.json`. |
| 45.2 | `tools/venv/bin/python labs/ch45/learned.py` | A learned controller (about 20 s). Flies Chapter 21's roll PID 400 times with random steps, gusts and nudges, trains a 4-32-32-1 network to copy it (behaviour cloning, pure NumPy), and flies both on a 20° step (model and rig truth), a 60° step and a large gust. Writes `results/learned.json` and `results/learned_series.npz`. |
| 45.3 | `tools/venv/bin/python labs/ch45/career.py [my_skills.csv]` | The 37-skill checklist with the chapters that teach each skill and the capstones that prove it; eleven roles with core and supporting skills; the fit of each role for the profile "after the book" and after each capstone path; your own profile from a CSV with columns `id` and `level` (0 to 3). Writes `results/career.json` and `results/checklist.md`. |

Then `tools/venv/bin/python labs/ch45/check_tools.py` runs the checks against hand
calculations, the design log, Chapters 21, 31 and 44, the sources file and the chapter
(134; without the book's source text, in the companion files, the 19 that read the chapter
are skipped and 115 run).

Outside facts (Swift, A2RL, swarms and shows, X-57, air-taxi companies, batteries,
hydrogen, Part 108, Remote ID, U-space, India's UTM framework, counter-drone, India's
drone policy and companies) are in `sources/web-facts.md`, with the date read.

What is ASSUMED:
- LiPo pack 150 Wh/kg; a silicon-anode pack at 85 % of the 450 Wh/kg cell.
- Hydrogen: tank 5 % hydrogen by mass, stack 50 % efficient and 800 W/kg, a 100 g
  buffer battery, stack sized for 1.3 times hover power.
- Drive efficiency 80 %; the air-taxi classes' masses, rotor areas and figures of merit.
- UTM: 15 m/s, 50 m separation in one height band, 30 s delay steps, outbound legs only.
- Radar cross-sections (drone and bird 0.01 m², micro drone 0.001 m²).
- The roles, their skills and the levels they need; the fit formula is a planning
  aid, not a hiring rule.

What the labs cannot show: real cells, fuel cells and tanks; real airspace with crewed
aircraft and weather; a learned controller trained by reinforcement learning on a
real drone; any company's actual hiring.
