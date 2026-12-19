# Chapter 3 labs — The Drone Engineer's Workbench

Everything here runs inside **WSL2 Ubuntu 24.04** on a Windows laptop (book section 3.1).
Copy this `labs/` folder to `~/DroneTech/labs` inside Ubuntu (not under `/mnt/c`).

| Folder | What | Book |
|---|---|---|
| `setup/` | `install_tools.sh` (apt packages + the `~/dt-venv` Python environment), `check_setup.py` (checks everything), `wslconfig.example` (copy to `C:\Users\<you>\.wslconfig`) | 3.1 |
| `python/` | `numpy_speed.py` (loop vs NumPy, best of five), `thrust_fit.py` + `thrust_test.csv` (least-squares fit, RD-2 hover speed; practice data) | 3.2, Worked example 3.2 |
| `git/` | `git_practice.sh` — builds a small RD-2 repository in a temporary folder; fixed author and dates, so the hashes match the book | 3.3 |
| `cpp/lowpass/` | First-order low-pass filter in C++ with CMake; `make_gyro_sample.py` makes the test signal, `plot_filter.py` checks the result | 3.4, Worked example 3.3 |
| `sitl/` | `ardupilot_sitl.sh`, `px4_sitl.sh` (install and run the simulators), `fly_mission.py` (Lab 3.1), `plot_mission.py`, and our real results: `sample_output*.txt`, `sample_flight_log*.csv` | 3.5, Lab 3.1, Worked example 3.4 |
| `notebook/` | `template.md` — a notebook entry, filled in with the Lab 3.1 flight | 3.7 |

## Quick start

```bash
bash ~/DroneTech/labs/ch03/setup/install_tools.sh      # once
python3 ~/DroneTech/labs/ch03/setup/check_setup.py

cd ~/DroneTech/labs/ch03/python && python3 thrust_fit.py && python3 numpy_speed.py
bash ~/DroneTech/labs/ch03/git/git_practice.sh

cd ~/DroneTech/labs/ch03/cpp/lowpass
python3 make_gyro_sample.py
cmake -S . -B build -G Ninja && cmake --build build
./build/lowpass gyro_sample.csv filtered.csv 20 && python3 plot_filter.py
```

## Lab 3.1 — fly a simulated waypoint mission

```bash
# terminal 1 (first time: bash ardupilot_sitl.sh install, then open a new terminal)
bash ~/DroneTech/labs/ch03/sitl/ardupilot_sitl.sh run
# start QGroundControl or Mission Planner on Windows (UDP 14550)
# terminal 2
cd ~/DroneTech/labs/ch03/sitl
python3 fly_mission.py --connect tcp:127.0.0.1:5762      # PX4: --connect udpin:0.0.0.0:14540
python3 plot_mission.py flight_log.csv                   # -> mission_plot.png
```

A freshly started simulator needs up to a minute before it may arm; the script prints each
pre-arm message while it waits. Compare your times with `sample_output.txt`
(ArduPilot Copter-4.7.3: touchdown at 97.8 s) and `sample_output_px4.txt` (PX4 v1.18.0 SIH).

Versions used in the book: ArduPilot Copter-4.7.3, PX4 v1.18.0, QGroundControl 5.1.5, Python 3.12+, pymavlink 2.4.
Files you generate (`build/`, `filtered.csv`, `flight_log.csv`, `*.png`) are not part of the labs.
