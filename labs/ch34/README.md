# Chapter 34 labs: path planning, autonomy and multi-drone systems

These labs make RD-2 decide for itself, and test each decision against the autopilot
underneath. Lab 34.1 compares seven planners on one map (grid, graph, sampling, field and
Q-learning). Lab 34.2 builds minimum-snap trajectories and flies them against ArduPilot's
own waypoints and splines. Lab 34.3 flies an inspection as a behaviour tree, with a weak
battery and a new obstacle. Lab 34.4 checks missions before take-off, flies round a known
zone with the flight controller's planner, and avoids unknown poles with a simulated stereo
camera. Lab 34.5 loses GNSS and comes home on optical flow or a VIO. Lab 34.6 assigns a
100-drone show by CAPT, replays the set-up errors of the Orlando show (NTSB DCA25LA065),
writes the pre-launch check and flies four RD-2s together. `check_tools.py` checks the
numbers the text uses against `sources/web-facts.md` and against the labs (56 checks).

## Software

| What | Where |
|---|---|
| ArduCopter 4.7.3 SITL (git d9c5097) | `tools/sitl/ardupilot` (Chapter 23) |
| Python 3.13, NumPy 2.5.5, SciPy 1.18.1, Shapely 2.2.0, pymavlink 2.4.50 | `tools/sitl/venv` (Shapely added for this chapter: `tools/sitl/venv/bin/pip install shapely`) |

None of `tools/` is in git. Every simulator runs under `nice -n 15`, in its own process
group, and is stopped when its flight ends. Run files and flight logs go to
`tools/sitl/run-ch34` (not in git; delete it to save space). `sim34.py` adds mission and
fence uploads and position-velocity-acceleration targets to Chapter 31's helper.

## Run (from the book's root folder; `P=tools/sitl/venv/bin/python`)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 34.1 | `$P labs/ch34/planners_lab.py` | 30 s | `results/planners.json`, `planners.npz` |
| 34.2 | `$P labs/ch34/minsnap_lab.py paper`, then without `paper` | 40 s + 5 min | `results/minsnap.json`, `minsnap.npz` |
| 34.3 | `$P labs/ch34/bt_lab.py` (or one case name) | 8 min | `results/bt.json`, `bt.npz` |
| 34.4 | `$P labs/ch34/avoid_lab.py check`, then without `check` (or case names), then `repeat` | 5 s + 12 min + 15 min | `results/avoid.json`, `avoid.npz`, `plans/*.plan` |
| 34.5 | `$P labs/ch34/gpsdenied_lab.py` (or one case name) | 5 min | `results/gpsdenied.json`, `gpsdenied.npz` |
| 34.6 | `$P labs/ch34/swarm_lab.py paper`, then without `paper` | 1 min + 4 min | `results/swarm.json`, `swarm.npz` |
| checks | `$P labs/ch34/check_tools.py` | 5 s | prints 56 checks |

Lab 34.4's `survey` plan is Chapter 28's `labs/ch28/results/rd2_survey.plan`. A run with
case names keeps the other cases' saved results. Lab 34.6's four simulators run at real
speed (the others at 5 times) so that their clocks stay together. To check your own mission:
`$P labs/ch34/rd2_precheck.py my_mission.plan` (prints each rule's PASS, WARN or FAIL; exit code 1 if any rule fails, so a script can block the upload).

## Files

| File | What it is |
|---|---|
| `plan2d.py` | The planners: `Map`, `dijkstra()`, `astar()`, `shortcut()`, `visgraph()`, `rrt()`, `rrt_star()`, `potential()`, `qlearn()` |
| `minsnap.py` | Minimum-snap trajectories, time allocation and corner rounding |
| `bt.py` | A small behaviour-tree engine: Sequence (reactive or with memory), Fallback, Condition, Action |
| `sim34.py` | SITL helper: start, parameters, missions, fences, Guided targets, logging |
| `rd2_precheck.py` | RD-2's pre-flight mission check (R213): QGroundControl `.plan` in, PASS or FAIL out, with warnings |
| `swarm.py` | Show grids and pictures, CAPT, synchronised paths, separation, Orlando replay, pre-launch check |
| `planners_lab.py` ... `swarm_lab.py` | Labs 34.1 to 34.6 |
| `check_tools.py` | Section "Tools": the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web, with its source and quotation |

## Results on the book's server (Intel Xeon 2.2 GHz)

| Lab | Result |
|---|---|
| 34.1 | Dijkstra 877.1 m (87,015 cells, 567 ms); A* 877.4 m (25,910 cells, 223 ms); weight 2: 934.5 m, 602 cells; shortcut 834.7 m; visibility graph 834.6 m; RRT median 1,026 m; RRT* 894.3 m; potential field stuck in the U; Q-learning first reached the goal after 875 flights, within 2 % of A* after 1,500 |
| 34.2 | Stop-and-go 81.5 s; minimum snap with equal-speed times 122.0 s, timed 82.4 s, rounded 76.2 s; SITL: waypoints 72.5 s, splines 75.6 s (28.5 m off the straight route), Guided minimum snap 71.5 s |
| 34.3 | Nominal SUCCESS in 211 s; battery fault: FC RTL 77.4 m inside the school, SmartRTL 0 m, the tree came home from P2 with 1,742 mAh and no failsafe; crane replanned 9.9 m clear; without re-sending the target RD-2 hovered until the FC's failsafe |
| 34.4 | Check: survey PASS, ch25_square FAIL, school_leg FAIL, detour PASS (warning), too_high FAIL, big_survey FAIL (-1,867 mAh); fence alone 39.6 m inside the school, OA_TYPE 2 7.5 m clear; poles (three flights at 5 and 3 m/s): 10 m/s always hits, 5 m/s hit or nearly hit with every setting, 3 m/s cleared by 5.1 to 6.2 m |
| 34.5 | No source: LAND 18.2 m from home; flow at 10 m 0.85 m; VIO (1 % drift) 3.02 m; flow at 30 m 0.66 m (estimate off by up to 4.6 m) |
| 34.6 | CAPT closest 1.44 m (bound 1.41), index order 62 pairs within 1 m; Orlando's errors 51 pairs, all caught by the check; four RD-2s: crossing 0.02 m, CAPT 2.76 m |
| checks | 56 of 56 pass |
