# Chapter 19 labs — PCB Design for Drone Electronics

The chapter's project is PM-19, a 60 A power module for 3S–4S drones, designed in KiCad 9 from
an empty folder. It holds a 0.5 mΩ four-terminal shunt, an INA240A3 current amplifier
(50 mV/A), an 11:1 voltage divider, a 5.2 V 3 A buck converter (LMR33630) for the flight
controller, a 3.3 V LDO and a JST-GH 6 connector wired like a Pixhawk power port.

Lab 19.1 builds the whole board with one command. Python scripts draw the schematic
(`pm19_sch.py`) and lay out the board (`pm19_pcb.py`) through KiCad's own file format and its
`pcbnew` Python module. KiCad's command-line tool then runs the electrical rules check (ERC) and
the design rules check (DRC) and writes the fabrication files. Open the result in the KiCad GUI
on Windows, move things, break things and run DRC again: that is the real exercise.

Lab 19.2 is the return-current lab. A 200-filament model of a trace above a ground plane shows
the return current spread out at DC and crowd under the trace at high frequency, and finds the
frequency where it changes over. A small 2D solver shows what a slot in the plane does.

Lab 19.3 is the PCB calculator: IPC-2221 trace widths, copper and via resistance, the Kelvin
error, microstrip impedance by formula and by the book's own field solver, capacitor
self-resonance, edge-rate knee frequency and the magnetic field of the battery current.

Lab 19.4 calibrates a power module for ArduPilot (`BATT_VOLT_MULT`, `BATT_AMP_PERVLT`,
`BATT_AMP_OFFSET`) from bench readings. The readings in the program are SIMULATED from the PM-19
design numbers with assumed errors; give it a csv of your own meter readings to calibrate a real
module.

The Python programs (labs 19.2–19.4) run in the `~/dt-venv` environment from Chapter 3, from the
book's folder, e.g. `python3 labs/ch19/calc/pcbcalc.py`. Each writes its results to
`labs/ch19/results/`. The chapter's figures are drawn from those files and from
`labs/ch19/kicad/out/pm19_geom.json`.

## Tools

### On Windows (the normal way)

Install KiCad 9 from kicad.org (about 1.5 GB with libraries). Open
`labs/ch19/kicad/pm19/pm19.kicad_pro`. The schematic, board, ERC, DRC, 3D viewer and plot
dialogs are all in the GUI. KiCad 9's own Python (Tools → Scripting Console, or
`C:\Program Files\KiCad\9.0\bin\python.exe`) can run `pm19_pcb.py` too.

### In WSL or Linux without root (how the book was built)

The book's server had no KiCad and no root access, so KiCad 9.0.2 was unpacked from Debian 13
packages into `tools/kicad/root` (676 MB, not in git). The same method works in WSL Debian:

```bash
mkdir -p tools/kicad/debs && cd tools/kicad/debs
apt-get download kicad kicad-symbols kicad-footprints libwxgtk3.2-1t64 libwxgtk-gl3.2-1t64 \
  libwxbase3.2-1t64 libocct-foundation-7.8 libocct-modeling-data-7.8 \
  libocct-modeling-algorithms-7.8 libocct-ocaf-7.8 libocct-data-exchange-7.8 \
  libocct-visualization-7.8 libngspice0 libgit2-1.9 libglew2.2 libglu1-mesa libnng1 \
  libprotobuf32t64 libsecret-1-0 libnotify4 libodbc2 libtbb12 libtbbmalloc2 libfreeimage3 \
  libopenexr-3-1-30 libimath-3-1-29t64 libraw23t64 libjxr0t64 libltdl7 libpcre2-32-0 \
  libhttp-parser2.9 libmbedcrypto16 libmbedtls21 libmbedx509-7 libopengl0
for f in *.deb; do dpkg -x "$f" ../root; done
```

`tools/kicad/kicad.sh` sets the library paths, a private home folder and the library
locations, then runs a KiCad program (`kicad.sh kicad-cli ...`, `kicad.sh pcbnew`) or Python
with `pcbnew` (`kicad.sh python3 script.py`, using the system Python 3.13). It copies KiCad's
default library tables into its home folder the first time; by hand that is:

```bash
H=tools/kicad/home/.config/kicad/9.0; mkdir -p $H
cp tools/kicad/root/usr/share/kicad/template/sym-lib-table $H/
cp tools/kicad/root/usr/share/kicad/template/fp-lib-table $H/
```

3D models come in a separate 348 MB package (`kicad-packages3d`). Only the 18 models PM-19 uses
were kept, in `tools/kicad/3dmodels`. The connectors, shunt and inductor that have no KiCad
model get simple box models written by `pm19_pcb.py` (`bodies.py`).

`kicad-cli pcb render` cannot load 3D models from an unpacked KiCad (its plugin folder is fixed
at build time), so the 3D pictures are made differently. `run.sh` exports a STEP file with
the models, and `render_fc.py` renders it in FreeCAD (Chapter 10's `tools/freecad`) under a
virtual X display.

## Run order

1. `bash labs/ch19/kicad/run.sh` is Lab 19.1 (about 30 s). In order it: draws the schematic,
   runs ERC (`pm19/erc.json`), exports the netlist, lays out and fills the board, runs DRC with
   the schematic-parity check (`pm19/drc.json`), then writes `out/`: Gerbers and drill file,
   pick-and-place csv, grouped BOM, schematic PDF and STEP model. Expected:
   ERC 0 violations; DRC 0 errors, 0 unconnected, 0 parity, and 4 `silk_edge_clearance`
   warnings because the XT60 footprints' silkscreen hangs over the board edge (Section 19.8).
   `RENDER=1 bash labs/ch19/kicad/run.sh` also renders `images/ch19/renders/pm19_*.png`.
2. `tools/kicad/kicad.sh python3 labs/ch19/kicad/export_geom.py` writes
   `out/pm19_geom.json`, the board's copper, pads, vias and outlines for the figures.
3. `python3 labs/ch19/returnpath/returnpath.py` is Lab 19.2 (about 20 s):
   `results/returnpath.json`.
4. `python3 labs/ch19/calc/pcbcalc.py` is Lab 19.3 (about 40 s, most of it the field solver):
   `results/pcbcalc.json`.
5. `python3 labs/ch19/calib/pm_calib.py` is Lab 19.4: `results/pm_calib.json`. With your own
   readings: `python3 labs/ch19/calib/pm_calib.py mine.csv`, columns `kind,true,adc`: one row
   per reading, `kind` is `V` or `I`, `true` is the meter's volts or amps and `adc` is the pin
   voltage the flight controller reports (Section 19.9).

## Files

| File | What it is |
|---|---|
| `kicad/sexp.py` | Writes KiCad's s-expression files |
| `kicad/schbuild.py` | Small schematic builder: symbols from KiCad's libraries, wires, labels, boxes, text |
| `kicad/pm19_sch.py` | The PM-19 schematic, eight blocks on one A4 sheet |
| `kicad/pm19_pcb.py` | Placement, routing, copper pours, stitching vias, rules; fills and saves the board |
| `kicad/bodies.py`, `step_bodies.py` | Box 3D models for the XT60s, shunt and inductor (VRML and STEP) |
| `kicad/export_geom.py` | Board geometry to json for the book's figures |
| `kicad/render_fc.py` | FreeCAD render of `out/pm19.step` |
| `kicad/run.sh` | The whole flow |
| `kicad/pm19/` | The KiCad project: `.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, netlist, reports |
| `returnpath/returnpath.py` | Filament model, DC plane solver, high-frequency band, slot detour |
| `calc/pcbcalc.py` | IPC-2221, resistances, microstrip formula and field solver, decoupling, fields |
| `calib/pm_calib.py` | ArduPilot battery-monitor calibration fit |

## Numbers marked ASSUMED or SIMULATED

The calibration readings of Lab 19.4 are simulated (resistor tolerances, amplifier offset and
meter noise are assumed). The convection coefficients of the thermal estimate (15 W/m²K in
still air, 50 W/m²K in prop wash) and the capacitor ESR and ESL values of the decoupling plot
are typical values, not measurements. Part numbers, pinouts and ratings come from the
manufacturers' datasheets listed in the chapter's Further reading.
