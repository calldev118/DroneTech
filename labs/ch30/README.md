# Chapter 30 labs — Linux, ROS 2 and Companion Computers

These labs put a companion computer next to a flight controller, in software. A small C
program measures how late Linux wakes a 1 kHz loop on the build server. Two Python
processes talk through real DDS (Cyclone DDS, the middleware ROS 2 uses) with packets
dropped on purpose, to see what each QoS setting does. Then a Python "companion" flies PX4
v1.18 (SIH simulator) in Offboard mode through the real PX4 bridge: PX4's uXRCE-DDS client,
the Micro XRCE-DDS Agent, and DDS topics with PX4's own message types. We starve PX4 of
messages on purpose, send it stale timestamps, and stop the companion in mid-flight.
ArduCopter 4.7.3 SITL does the same in GUIDED mode. The last labs work out RD-2's
companion-computer budget with Chapter 14's model, the serial bandwidth to the flight
controller, and the frame conversions between PX4 (NED/FRD) and ROS (ENU/FLU).
`check_tools.py` checks the numbers the text uses against the source excerpts in
`sources/` and against the labs themselves.

**ROS 2 itself is not installed on the build server.** There is no ROS 2 for Debian 13,
and installing one through a downloaded package manager was not approved. So the labs use
the same layers ROS 2 sits on: DDS topics named and typed exactly as ROS 2 names them
(`rt/...`, `pkg::msg::dds_::Type_`), ROS 2 Jazzy's QoS presets, and an MCAP bag in ROS 2's
format. The `rclpy` code in the chapter is written against ROS 2 Jazzy's API (checked
against its source in `sources/`) but was not run here.

## Software

| What | Where |
|---|---|
| Cyclone DDS 11.1.1 (Python, pip) | `tools/venv` and `tools/sitl/venv` |
| mcap 1.7.0 (pip) | `tools/sitl/venv` |
| Micro XRCE-DDS Agent v3.0.2 (git a88c712), built from source | `tools/dds/agent`, rebuilt by `tools/dds/build_agent.sh`, run with `tools/dds/run_agent.sh` |
| Fast DDS 3.1.2 and Fast CDR 2.2.5 (Debian 13 packages, unpacked, not installed) | `tools/dds/root` |
| PX4 v1.18.0 SITL (SIH) and ArduCopter 4.7.3 SITL | `tools/sitl` (Chapter 28) |

Apart from `tools/dds/build_agent.sh` and `run_agent.sh`, none of `tools/` is in git.
On Ubuntu 24.04, which has only Fast DDS 2.11 (`libfastrtps`), `build_agent.sh` builds the
agent with its own "superbuild" instead: it downloads Fast DDS and Fast CDR and builds them
too (about 15 minutes on two cores; Fast DDS 3.3.1 when tested). It needs
`sudo apt install -y build-essential cmake git libasio-dev libtinyxml2-dev` once (OpenSSL
is optional: only Fast DDS's security plugins use it). `SUPERBUILD=1` forces this route on
any Linux. The lab in this chapter was re-run, 34 of 34 checks passing, with an agent built
this way against only those packages. On the book's Debian 13 machine the agent was configured with
`UAGENT_USE_SYSTEM_FASTDDS=ON`, `UAGENT_USE_SYSTEM_FASTCDR=ON`, `UAGENT_LOGGER_PROFILE=OFF`
(its logger does not build with Debian's fmt 10) and `UAGENT_P2P_PROFILE=OFF`, against the
unpacked Debian files.

## What is where

| File | What it does |
|---|---|
| `linux/jitter.c` | A 1 kHz loop that sleeps to absolute deadlines (`clock_nanosleep`, `TIMER_ABSTIME`) and records how late each wake-up was. Arguments: rate, seconds, output file, timer slack, and whether to ask for `SCHED_FIFO`. |
| `linux_lab.py` | Lab 30.1: compiles `jitter.c` into `build/` (not in git) and runs it for 30 s each: default timer slack, 1 ns slack (and `SCHED_FIFO` asked for; refused here), 1 ns slack at `nice 15`, and the same loop in Python. Records the kernel's settings. Writes `results/linux.json`, `linux_series.npz`. About 2 min. |
| `ddsnet.py` | DDS on loopback only (domain 42), with Cyclone's test option that drops a share of outgoing packets; ROS 2 message types (`Header`, `PoseStamped`, `Image`, `String`) as Cyclone dataclasses with ROS 2's DDS names. |
| `dds_lab.py` | Lab 30.2: a publisher and a subscriber, each its own process. A pose at 50 Hz, best effort against reliable, at 0, 10 and 30 % packet loss; a 640 x 480 image at 10 Hz with 1 % loss and two packet sizes; a late joiner with volatile and transient-local durability; a best-effort writer with a reliable reader. Writes `results/dds.json`. About 3 min. |
| `px4dds.py` | PX4's messages for DDS: reads PX4's `.msg` files and builds a Cyclone dataclass for each, with PX4's DDS names and version suffixes; PX4's command and mode numbers; the size PX4's own serialiser uses (from the SITL build) and `dds_topics.yaml`'s rate limits. |
| `fastdds_localhost.xml` | Keeps the agent's Fast DDS on 127.0.0.1. |
| `offboard_lab.py` | Lab 30.3: starts the agent and PX4 SIH (RD-2), joins DDS as the companion, records an MCAP bag, measures command round trips, switches to Offboard, arms, climbs to 5 m and flies a 10 m square; then streams at 1.25 Hz, at 0.8 Hz, and at 10 Hz with stamps 1.5 s old; then flies east at 3 m/s and stops the companion. A thread plays the RC pilot (centred sticks, 10 Hz) so PX4 has a manual fallback. Lands and reads PX4's parameters. Writes `results/offboard.json`, `offboard_series.npz`, `offboard.mcap`. About 3 min. |
| `guided_lab.py` | Lab 30.3, ArduPilot part: ArduCopter SITL with RD-2's parameters in GUIDED mode. Velocity 3 m/s east for 5 s and then silence, with `GUID_TIMEOUT` 3.0 (default) and 0.5 s; then a single position target 40 m east. Writes `results/guided.json`. About 4 min. |
| `timesync_lab.py` | Lab 30.4: reads the odometry ages that `offboard_lab.py` stored and finds the clock drift and PX4's time-sync resets; compares them with PX4's filter (`Timesync.cpp`). Writes `results/timesync.json`. |
| `companion_lab.py` | Lab 30.5: each companion board on RD-2 with Chapter 14's model (`labs/ch14/system.py`): mass, power through a 90 % 5 V converter, hover time new and at end of life, thrust-to-weight, margins to R1 and R3. Board masses and powers marked ASSUMED are typical, not measured. Writes `results/companion.json`. |
| `tf_lab.py` | Section 30.8: NED/FRD to ENU/FLU, and a small transform tree (map, base_link, camera_link, camera_optical) turning a camera detection into a PX4 setpoint. Writes `results/tf.json`. |
| `ros2/` | The same ideas as real ROS 2 code, **not run here**: `offboard_node.py` (RD-2's offboard node in rclpy for PX4 v1.18), `inspect_action.py` (an action server sketch), `rd2_launch.py` (a launch file). Written against ROS 2 Jazzy's API, checked against its source. |
| `docker/Dockerfile` | RD-2's companion software in a container on `ros:jazzy-ros-base`, **not built here** (no Docker on the build server). |
| `check_tools.py` | Section 30.9: 34 checks (PX4 message sizes and names, QoS and timeouts against the sources, Linux timing, DDS delivery against (1 - p)^N, the Offboard and GUIDED results, the time-sync model, the budget against Chapter 14, bandwidth, frames, the opening story's quotations). |
| `sources/` | Excerpts: PX4 v1.18.0 (topic names, QoS, Offboard check, parameters, timestamps, time sync), ArduPilot 4.7.3 (`GUID_TIMEOUT`), ROS 2 Jazzy (QoS presets, message definitions), Cyclone DDS's options; `web-facts.md` has every web fact with its URL and quotation (Ingenuity, boards, ROS 2 releases, PX4 docs, Skydio, India). |

## Running

```
tools/venv/bin/python labs/ch30/linux_lab.py
tools/venv/bin/python labs/ch30/dds_lab.py
tools/sitl/venv/bin/python labs/ch30/offboard_lab.py
tools/sitl/venv/bin/python labs/ch30/guided_lab.py
tools/venv/bin/python labs/ch30/timesync_lab.py
tools/venv/bin/python labs/ch30/companion_lab.py
tools/venv/bin/python labs/ch30/tf_lab.py
tools/sitl/venv/bin/python labs/ch30/check_tools.py
```

The simulator labs use their own run folder (`tools/sitl/run-ch30`), DDS domain 42 on
loopback only, and stop everything they start. They run at `nice 10`.

## Results on the build server

The server is a 4-vCPU cloud machine (Debian 13, kernel 6.12 with voluntary preemption,
250 Hz tick) that also runs other services, so the Linux timings are those of a busy
general-purpose machine, not of a tuned companion board. PX4 SIH ran at about 97 % of real
time here (Lab 30.4), so PX4's clock drifts 30 ms each second against the server's.
