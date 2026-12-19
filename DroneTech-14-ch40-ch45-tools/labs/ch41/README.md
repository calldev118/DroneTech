# Chapter 41 labs: safety, reliability and cybersecurity

Run from the book's folder. Labs 41.3 and 41.4 use ArduCopter 4.7.3 SITL (built in
Chapter 3, linked as Appendix I shows) with `tools/sitl/venv`, through `fly41.py`, which wraps Chapter 40's
`fly40.py` (quad X set explicitly, Chapter 31's corrected frame file, Chapter 39's bench
file) and adds the simulator's true state (`SIM_STATE`) at 20 Hz. They run at 10 times
real time under `nice` and stop only the process group they started. The other labs use
`tools/venv` and take seconds.

| Lab | Command | What it does |
|---|---|---|
| 41.1 | `tools/venv/bin/python labs/ch41/sora.py` | RD-2's hazard log and risk matrix; JARUS SORA 2.5 for three missions (iGRC, mitigations, ARC, SAIL, OSOs, containment); impact energy against 14 CFR 107.120 |
| 41.2 | `tools/venv/bin/python labs/ch41/fmea_fta.py` | FMEA with RPNs; the loss-of-control fault tree for the quad and a PPNNPN hexa: minimal cut sets (MOCUS), exact probability, common causes, importance, a coverage sweep and a Monte Carlo check |
| 41.3 | `nice -n 15 tools/sitl/venv/bin/python labs/ch41/failsafe.py` | ArduCopter's failsafe decisions as a state machine, checked against four safety properties in 1,904 event orders for `FS_OPTIONS` 18 and 26; three SITL flights confirm the findings (about 3 min; `--model` for the model only) |
| 41.4 | `nice -n 15 tools/sitl/venv/bin/python labs/ch41/chute.py` | motor 1 fails at 40 m, 15 SITL flights with the automatic, sink-rate and fast parachute triggers; a replica of `parachute_check()`'s counter at 400 and 250 Hz; canopy sizing and the lowest safe failure height (about 10 min; `--model` reruns the model from the saved flights) |
| 41.5 | `tools/venv/bin/python labs/ch41/reliability.py` | MTBF bounds and demonstration hours; a Weibull fit with suspensions; Crow-AMSAA growth; MC/DC of a C copy of the parachute check (`mcdc/chute_rule.c`, GCC 14 `-fcondition-coverage`); cppcheck on it and on `crash_check.cpp` |
| 41.6 | `tools/venv/bin/python labs/ch41/cyber.py` | STRIDE and an attack tree for RD-2; EdDSA (BLAKE2b) signing in Python, checked against ArduPilot's own `AP_CheckFirmware` and Monocypher (`sign/check_fw.cpp`) on seven test images |

Builds and simulator runs go to `tools/sitl/run-ch41/` and are not committed. Lab 41.5
needs GCC 14 or later with its `gcov` (Ubuntu 24.04's own `gcc` is 13: `sudo apt install
gcc-14`, which the program finds by itself) and cppcheck (`tools/cppcheck/run.sh`, or
`sudo apt install cppcheck`); Lab 41.6 needs `g++` and reads
ArduPilot's tree in `tools/sitl/ardupilot` without changing it.

Set `DRONETECH_GUARD` to a script that waits while the machine is busy if the computer
is shared (the SITL labs call it before each simulator start).

Then `tools/venv/bin/python labs/ch41/check_tools.py` (94 checks).

Results are in `results/`. Every outside fact is in `sources/web-facts.md`. What is
ASSUMED: the failure rates and probabilities of Lab 41.2; the hazard scores of Lab 41.1
and the missions' population densities; the canopy's drag coefficient and opening time in
Lab 41.4 (SITL's parachute has no canopy physics: it only reports the release); the
fleet, life-test and development data of Lab 41.5 (simulated); the attack costs of
Lab 41.6. The parachute finding (Lab 41.4) is from SITL and the code; it has not been
tested on a real flight controller.
