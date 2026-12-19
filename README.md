# DroneTech: companion files

These are the companion files of the book **Complete Drone Engineering: Design, Build,
Program, Fly and Certify Unmanned Aircraft** by G. K. VYRON. They hold every program behind
the book's worked examples, labs and figures, the flashcards and RD-2's design log.

| Folder | What is in it |
|---|---|
| `labs/` | One folder per chapter, `labs/ch01` to `labs/ch45`. Each has a `README.md` that says what to install, the order to run the programs in and what each one writes. `results/` folders hold the book's own results, so you can compare yours. |
| `flashcards/` | 45 Anki decks, `ch01.csv` to `ch45.csv` (Appendix L). |
| `design/` | `reference-drones.md`: RD-2's design log, decisions R1 to R320. |
| `images/` | Four photographs that the Chapter 32, 33 and 35 labs read (credits in `images/CREDITS.md`). |
| `tools/` | Empty at first: you install programs here as the chapters ask (Appendix I). It already has four small helper scripts the labs call: `freecad/fc.sh`, `kicad/kicad.sh`, `dds/build_agent.sh` and `dds/run_agent.sh`. |
| `setup_envs.sh`, `requirements/` | Make the book's Python environments in one go (below). |

## Set up once

The book's set-up is Windows with WSL2 and Ubuntu 24.04, or Ubuntu on its own computer
(Chapter 3 and Appendix I). Everything below runs inside Ubuntu.

1. Install WSL2 and Ubuntu 24.04 as Chapter 3 shows (`wsl --install -d Ubuntu-24.04` in
   an administrator PowerShell, then restart).
2. Put these files in `~/DroneTech`, inside Ubuntu, not under `/mnt/c`:

   ```bash
   git clone https://github.com/calldev118/DroneTech ~/DroneTech
   cd ~/DroneTech
   ```

   Or download the ZIP from the repository page and unpack it so that `labs/` ends up in
   `~/DroneTech/labs`.
3. Install the compilers, Git, Python and `~/dt-venv` (Chapter 3), then the book's Python
   environments:

   ```bash
   bash labs/ch03/setup/install_tools.sh     # needs your Ubuntu password once
   bash setup_envs.sh                        # tools/venv and tools/sitl/venv, about 3 GB
   bash setup_envs.sh --ml                   # only for Chapter 33: PyTorch, 1.5 GB more
   python3 labs/ch03/setup/check_setup.py    # what is still missing?
   ```

4. Install the simulators when Chapter 3 asks for them:
   `bash labs/ch03/sitl/ardupilot_sitl.sh install` and `bash labs/ch03/sitl/px4_sitl.sh install`.
   From Chapter 17 on the labs look for them inside the book's folder, so link them in once
   (Appendix I):

   ```bash
   mkdir -p ~/DroneTech/tools/sitl
   ln -s ~/ardupilot      ~/DroneTech/tools/sitl/ardupilot
   ln -s ~/PX4-Autopilot  ~/DroneTech/tools/sitl/PX4-Autopilot
   ```

   Run `bash setup_envs.sh` again after PX4 is installed: it then adds PX4's own Python
   packages, which Chapter 26's PX4 build needs.

## The Python environments

| Environment | Used by | Run a program with |
|---|---|---|
| `~/dt-venv`, the same as `tools/venv` | Chapters 1 to 24, and the Chapter 25 to 45 programs whose README says `tools/venv` | `python3 labs/ch14/system.py` (Chapter 3 activates `~/dt-venv` in every terminal), or `tools/venv/bin/python ...` |
| `tools/sitl/venv` | Every lab that flies ArduPilot or PX4 in simulation, Chapters 17 to 44 | `tools/sitl/venv/bin/python labs/ch25/check_tools.py` |
| `tools/ml/venv` | Chapter 33 | `tools/ml/venv/bin/python labs/ch33/check_tools.py` |

`setup_envs.sh` makes `tools/venv` a link to `~/dt-venv` when that exists, so packages that
later chapters add to either name land in one place. The versions are pinned in
`requirements/` to the ones the book's results were made with.

## Running the labs

Run everything from the book's folder:

```bash
cd ~/DroneTech
python3 labs/ch14/system.py                    # a Chapter 14 program
tools/sitl/venv/bin/python labs/ch31/check_tools.py
```

Each chapter's `README.md` gives the run order and how long each program takes. Chapters 21
to 45 also have `check_tools.py`, which checks the chapter's programs against the firmware
sources, independent code and the book's own numbers, and prints `PASS` or `FAIL` for each
check.

Some programs need more than Python. The chapter READMEs say how to get each one:

| Chapters | Program |
|---|---|
| 3 to 44 | ArduPilot Copter-4.7.3 and PX4 v1.18.0 in simulation (SITL); ArduPlane 4.7.3 from Chapter 36 |
| 6, 7, 36 | XFOIL 6.99 (`sudo apt install xfoil`) |
| 10, 19 | FreeCAD 1.0 or later |
| 11, 39 | ngspice (`sudo apt install ngspice`) |
| 15, 16, 17, 26 | GNU Arm toolchain 15.2 (and Renode 1.17 for Chapters 15 to 17) |
| 16 | FreeRTOS kernel V11.3.3 |
| 16, 17, 41 | cppcheck (`sudo apt install cppcheck`) |
| 41 | GCC 14 for MC/DC coverage (`sudo apt install gcc-14`; Ubuntu 24.04's own `gcc` is 13) |
| 19 | KiCad 9 |
| 27 | nec2c |
| 28 | headless Chromium |
| 29 | RTKLIB 2.4.3 and about 270 MB of GNSS data (`labs/ch29/fetch_data.py` downloads it) |
| 30 | Micro XRCE-DDS Agent (`bash tools/dds/build_agent.sh`; on Ubuntu first `sudo apt install -y libasio-dev libtinyxml2-dev`; about 15 min to build) |
| 35 | ffmpeg (`sudo apt install ffmpeg`) |

## Flashcards

In Anki: File, Import, and choose `flashcards/chNN.csv`. The first lines of each file set
the comma separator and the tag column (`DroneTech::chNN`). Import one chapter at a time, as
you read it.

## What was tested

Before these files were published, they were unpacked from this ZIP into an empty folder
and every program was run the way this README says, in December 2026:

- **Computer and Python.** Linux on x86-64 (a Debian 13 machine standing in for Ubuntu
  24.04), Python 3.12.16, the version Ubuntu 24.04 has. `setup_envs.sh --ml` made the three
  environments from scratch and installed every version pinned in `requirements/`.
- **Every chapter.** About 430 programs in `labs/`, then each chapter's `check_tools.py`:
  all 1,379 checks of Chapters 21 to 45 pass. Programs that only calculate gave results
  identical, byte for byte, to the ones in `results/`.
- **Simulators.** Labs that fly ArduPilot or PX4 SITL, time something, or mesh a part give
  slightly different numbers on every run (the simulators run in real time on a computer
  that is doing other things). The checks allow for this. Where the book quotes such a
  number, expect yours to differ a little: a landing a few centimetres away, a timing a
  few per cent off.
- **Run by hand as well.** Labs 3.1 and 4.1 against ArduCopter SITL (landed after 100 s,
  as in the book); the Chapter 10 FreeCAD models, drawings and renders through
  `tools/freecad/fc.sh`; the Chapter 19 KiCad flow (ERC 0, DRC only the 4 expected
  silkscreen warnings) and its renders; the Chapter 26 CI script (all four stages); the
  Chapter 28 first pymavlink program; the Chapter 30 DDS agent built on the Ubuntu route.
- **Not run.** The ROS 2 files in `labs/ch30/ros2/` and the Dockerfile (there was no ROS 2
  or Docker on the test machine, as that chapter's README says). Labs that would use real
  hardware come with example data, and their programs were run on that data.
- **Chapters 43 to 45.** A few of their checks compare numbers with the book's own source
  text, which is not part of these files. They print `SKIP` and are not counted.

If a program does not work for you, check first that you made the environments with
`setup_envs.sh` and ran the chapters' programs in the order their README gives: many
labs read what an earlier one wrote.

## Copyright

Copyright © 2026 Growth Academy. All rights reserved. Written by G. K. VYRON for the book
*Complete Drone Engineering*, published by Growth Academy. The programs and flashcards are
for readers of the book.
The photographs in `images/` and the third-party data that some labs download keep their
own licences, given in `images/CREDITS.md` and in each chapter's README.
