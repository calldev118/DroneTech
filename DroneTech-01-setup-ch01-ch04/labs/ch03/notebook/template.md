# Notebook entry — 2026-12-15 (Tue), 17:00–17:45

**Aim:** fly the Lab 3.1 mission in ArduPilot SITL and compare the time with my prediction (Worked example 3.4).

**Set-up**
- Laptop: Windows 11, 16 GB; WSL2 Ubuntu 24.04, `.wslconfig` memory=10GB swap=8GB
- ArduPilot Copter-4.7.3 (git `d9c5097c`), started with `ardupilot_sitl.sh run` (defaults, `-w`)
- Script: `labs/ch03/sitl/fly_mission.py` (rd2 repo commit: ________ )
- Ground station: QGroundControl 5.1.5 on Windows, UDP 14550

**What I did**
1. Started SITL, waited for `AP: EKF3 IMU0 initialised`.
2. `python3 fly_mission.py --connect tcp:127.0.0.1:5762`

**What happened** (numbers with units)
- Pre-arm checks held arming for 33 s ("Need Position Estimate").
- Waypoint 2 started at 13.3 s; RTL at 51.4 s; touchdown ("SIM Hit ground") at 97.8 s; disarmed 100.0 s.
- Prediction 1 (distance ÷ speed): 69.7 s. Prediction 2 (with acceleration): 85.7 s. Measured: 97.8 s.
- Log: `sim/2026-12-15_lab3-1/flight_log.csv`, plot `mission_plot.png`.

**Surprises / problems**
- Take-off took 13.3 s, not 8 s: jerk-limited start and stop, spool-up.
- Corners 1 and 2 cut by about 1.2 m; corner 3 hit exactly (next item was RTL).

**Next step**
- Repeat with `param set WP_SPD 5` and check that the legs take the time model 2 predicts.
