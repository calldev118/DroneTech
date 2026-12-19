# Chapter 26 labs — Inside the Autopilot: Firmware Development

This chapter adds RD-2's own firmware to both autopilots without changing either autopilot's
source tree. On PX4 v1.18 a TFmini-S LiDAR driver (`rd2_tfmini`) and a watch module
(`rd2_watch`, with its own uORB message and five parameters) are built from outside the tree.
The watch predicts where RD-2 would stop if it braked now and cross-checks the LiDAR against
the EKF height. On ArduCopter 4.7.3 the same driver and watch are Lua scripts, and a third
script adds a flight mode, "Quick survey". Host tests run both parsers and the Lua driver
before anything flies, and they find a real fault in PX4's TFmini parser on a PC. SITL runs
inject faults into the LiDAR line and fly out past the geofence at four speeds. A CI script
runs the whole ladder on every change.

## What is where

| File | What it does |
|---|---|
| `px4/src/CMakeLists.txt`, `px4/msg/CMakeLists.txt` | Lab 26.1: the folder that PX4's `EXTERNAL_MODULES_LOCATION` points at. Lists the two modules and the message. |
| `px4/msg/Rd2Watch.msg` | Section 26.1: the `rd2_watch` topic. It has ten fields and three flags, 41 bytes of data, and 48 bytes once generated. |
| `px4/src/rd2_tfmini/` | Section 26.4: `tf_frame.hpp` (the sliding-window parser, no PX4 code, shared with the tests), `Rd2Tfmini.cpp` (work item on the serial port's queue, every 5 ms, publishes `distance_sensor` with device ID 9,895,997), `cpu_time.hpp` (thread CPU clock). |
| `px4/src/rd2_watch/` | Section 26.5: `Rd2Watch.cpp` (20 Hz on `lp_default`: stop point, LiDAR check, warnings, `rd2_watch`), `module.yaml` (`RD2_LIM_HOR`, `RD2_STOP_TAU`, `RD2_STOP_ACC`, `RD2_RNG_TOL`, `RD2_RNG_HMAX`). |
| `build/build_px4.sh` | Lab 26.1: configures PX4 out of tree into `tools/sitl/run-ch26/px4-build` and builds with `nice -n 15 ninja -j 2`. The PX4 tree is only read. |
| `ardupilot/scripts/rd2_tfmini.lua` | Section 26.6, Labs 26.2 and 26.5: the Lua driver (`RNGFND1_TYPE` 36, a port with `SERIALn_PROTOCOL` 28). It parses at most the newest 64 bytes per run. |
| `ardupilot/scripts/rd2_watch.lua` | Lab 26.5: the watch in Lua. It has the same five parameters (`param:add_table(26, "RD2_", 5)`) and logs `RD2W`. |
| `ardupilot/scripts/rd2_qsurvey.lua` | Lab 26.5: mode 101 "Quick survey" (QSRV). It flies 4 lanes of 40 m, 10 m apart, steers with velocity targets and ends in Brake. |
| `tests/test_parser.cpp`, `tests/run_tests.py` | Lab 26.2: both parsers on 6 streams of 20,000 frames, built with each `char` rule and the sanitizers on. Also a benchmark, the Lua tests and the Arm check. Writes `results/parser.json`. |
| `tests/arm_char_rule.cpp` | Lab 26.2: compiled for the Cortex-M7 with the Arm GCC of Chapter 15. Its `static_assert` passes there (unsigned `char`) and fails on the PC. |
| `tests/build_host_lua.sh`, `tests/lua_shim/` | Builds `rd2lua`: ArduPilot's own Lua 5.3.6 for the host, with a heap limit, an instruction-count hook and a CPU clock. |
| `tests/test_lua_driver.lua`, `tests/rd2_tfmini_v1.lua` | Lab 26.2: 8 tests of the Lua driver with mocked `serial`, `rangefinder`, `gcs` and `millis`. The first driver version is kept so the test can show it failing. |
| `sim/sim26.py` | `PX4Dev` (PX4 with RD-2's modules, fed by `TfminiPty`, a TFmini-S on a pseudo-terminal with faults) and `APDev` (ArduCopter SITL with two simulated TFmini sensors and the scripts). Builds on `labs/ch25/sitl/sitl.py`. |
| `sim/px4_lab.py` | Labs 26.3 and 26.4: `lidar` (8 m hover, three faults), `stop5` to `stop12` (fly out, fence on at 300 m), `console` (uorb top, work_queue status), `smoke` (for CI). |
| `sim/ap_lab.py` | Lab 26.5: the three scripts in one ArduCopter flight. Writes `results/ap_lua.json`. |
| `sim/analyse.py` | Reads the ULogs and the DataFlash log and writes `results/analysis.json` (LiDAR, stop runs with the fit of τ and a, QSRV track, rangefinder pairs, script memory). |
| `ci/ci.sh` | Lab 26.6: stages host, build, meta and sitl, timed, stopping at the first failure. Writes `results/ci.json`. |
| `ci/example-workflow.yml` | The same ladder as a GitHub Actions workflow. It is NOT enabled: it is not in `.github/`. |
| `check_tools.py` | Section 26.9: 10 checks against the sources, the generated code, the live console and the logs. |
| `results/` | What the programs write. The figures (`figures/src/ch26/make_ch26.py`) read these files. `terminal.txt` is the real output shown in Figure 26.9. |

The logs (`tools/sitl/run-ch26/logs/`, about 150 MB) and the PX4 build folder
(`tools/sitl/run-ch26/px4-build`, about 1 GB) are not kept in git. Run the labs again to make
them.

## Running

Run these from the book's folder. You need Chapter 3's tools, set up as Appendix I shows (`tools/sitl` with PX4 built
once as `px4_sitl_sih` and ArduCopter for SITL; `tools/sitl/venv` with pymavlink 2.4.50 and
pyulog 1.4.0), the PC's g++, and the Arm toolchain of Chapter 15 in `tools/arm`. Without the
Arm toolchain, the Arm check is skipped.

```bash
labs/ch26/build/build_px4.sh                                   # Lab 26.1: ~4 min first time
python3 labs/ch26/tests/run_tests.py                           # Lab 26.2: ~4 s
tools/sitl/venv/bin/python labs/ch26/sim/px4_lab.py lidar console   # Lab 26.3: ~2 min
tools/sitl/venv/bin/python labs/ch26/sim/px4_lab.py stop5 stop8 stop10 stop12  # 26.4: ~6 min
tools/sitl/venv/bin/python labs/ch26/sim/ap_lab.py             # Lab 26.5: ~3 min
tools/sitl/venv/bin/python labs/ch26/sim/analyse.py            # seconds
labs/ch26/ci/ci.sh                                             # Lab 26.6: ~40 s
tools/sitl/venv/bin/python labs/ch26/check_tools.py            # must print 10 of 10 pass
```

Every heavy step runs under `nice` with two compiler jobs (`JOBS=4` for more). The labs stop
only the processes they started. `ci_after_edit.json` is `ci.json` copied after changing a
comment in `Rd2Watch.cpp`. Check 10 and Figure 26.12 read that copy.

## What is measured, what is assumed, what is simulated

* **From PX4 v1.18.0's source:** the TFmini parser (`src/drivers/distance_sensor/tfmini`),
  the work-queue stack sizes (`platforms/common/px4_work_queue/Kconfig`), the 6C's flash map
  and `firmware.prototype` (board 56, 1,966,080 bytes), the uploader's commands
  (`Tools/px4_uploader.py`), the `DeviceId` layout, the message generator's field order.
* **From ArduCopter 4.7.3's source:** the scheduler table (`Copter.cpp`: on a multicopter 51 tasks,
  13 of them fast), the Benewake strength rule, `SCR_VM_I_COUNT` 10,000, `SCRIPTING_HEAP_SIZE` 200 / 100 /
  43 KB by memory class, the ChibiOS UART receive buffer (`UARTDriver.cpp`), the custom-mode
  path through `ModeGuidedCustom` and why position targets do not reach it.
* **Measured on the book's server (2 cores, low priority):** build times and steps, CPU per run
  of the modules (thread CPU clock) and of the Lua driver on the host, the parser benchmark,
  CI stage times. These are PC numbers. The H7's must be measured on the bench (Chapter 39).
* **ASSUMED:** RD-2's watch constants τ 0.5 s and a 2.5 m/s² (Worked example 25.11); the 1.7 MB
  image and 2 ms per upload chunk (Worked example 26.4); 200 MB/s for short copies on the H7;
  2.5 KB per task stack in the work-queue comparison.
* **SIMULATED:** every flight. The TFmini-S on a pseudo-terminal has no baud rate, no electrical
  noise and only the faults we chose. ArduPilot's simulated TFmini sends 5 frames a second, not
  100. PX4 runs in lockstep, so its `perf` counters show simulated time. The `SCR` log's run
  times are simulated time in 833 µs steps.

## With the real drone

* **R149:** keep both autopilot trees unchanged at the recorded release; send fixes upstream.
* **R150, R151:** start `rd2_tfmini` and `rd2_watch` from the SD card's `etc/extras.txt` (PX4)
  or copy the scripts to `APM/scripts` (ArduPilot), and log `rd2_watch` / `RD2W` on every
  flight. Limit speed to 10 m/s beyond 400 m from home.
* **R152:** before the bench, run `run_tests.py`, including the Arm check.
* **R153:** every change passes `ci.sh`, then HITL and the bench (Chapters 31, 39), then flight.
* **R154:** check the Lua scripts' `SCR` memory and run time on the real board.
* **R155:** recheck the Lua mode's position-target problem at each new ArduPilot release.
