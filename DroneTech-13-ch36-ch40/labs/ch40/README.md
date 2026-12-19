# Chapter 40 labs: flight testing, log analysis and maintenance

Run from the book's folder. The simulator labs use ArduCopter 4.7.3 SITL (built in
Chapter 3, linked as Appendix I shows) with `tools/sitl/venv`; they run at 10 times real time under `nice` and stop
only the process group they started. Every simulated flight sets the frame explicitly
(`FRAME_CLASS 1`, `FRAME_TYPE 1`, quad X; see Chapter 39) and uses Chapter 31's corrected
frame file and Chapter 39's bench file (`fly40.py`).

| Lab | Command | What it does |
|---|---|---|
| 40.1 | `tools/venv/bin/python labs/ch40/test_cards.py` | RD-2's seven test cards T1 to T7 with a prediction, band, stop rule and pass rule on each (`results/test_cards.md`, ready to print) |
| 40.2 | `nice -n 15 tools/sitl/venv/bin/python labs/ch40/flight_tests.py` | flies the cards in SITL (four flights: programme, wind, payload, endurance) and judges each from its DataFlash log; drag fit from the speed steps (about 6 min) |
| 40.3 | `nice -n 15 tools/sitl/venv/bin/python labs/ch40/log_doctor.py` | nine flights of the same short test card, eight with one injected fault; diagnoses the logs blind and scores itself (about 4 min) |
| 40.4 | `nice -n 15 tools/sitl/venv/bin/python labs/ch40/crash_lab.py` | motor 1 fails at 20 m: the crash timeline from the log; then a simple model of Ingenuity's Flight 6 timing fault (`--model` for the model only, seconds) |
| 40.5 | `tools/venv/bin/python labs/ch40/maintenance.py` | pack health from the logs, trend watching (3-sigma and CUSUM, 500 simulated fleets), the service plan for a year |

`flight_tests.py --read` and `log_doctor.py --read` analyse the kept logs again without
flying. The logs themselves (`.BIN`, about 17 MB each) stay in `tools/sitl/run-ch40/` and are not
committed; open them in any ArduPilot log viewer, or with `logread.py`.

Set `DRONETECH_GUARD` to a script that waits while the machine is busy if the computer
is shared (the labs call it before each simulator start).

Then `tools/sitl/venv/bin/python labs/ch40/check_tools.py` (78 checks).

Results are in `results/`. Every outside fact is in `sources/web-facts.md`. What is
ASSUMED: the fleet trend numbers and the service intervals in Lab 40.5, the gains and the
30 frames/s camera of the timing model in Lab 40.4. The simulator's own limits
(Chapter 31: power in proportion to thrust, perfect position knowledge) are stated where
they matter: SITL cannot close the open issues that need real flights.
