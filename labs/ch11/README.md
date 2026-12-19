# Chapter 11 labs — Electronics and Power Electronics for Drones

Two kinds of program live here.

- **Plain Python** (the power path, MOSFET losses, sensing, regulators, grounding, wiring): run in
  the `~/dt-venv` environment from Chapter 3 (NumPy, SciPy, Matplotlib). `source ~/dt-venv/bin/activate`,
  then e.g. `python3 labs/ch11/circuit/power_path.py` from the book's folder.
- **SPICE netlists** in `spice/` (`.cir` files): plain SPICE that opens in **LTspice** (Windows,
  macOS) or runs in **ngspice** (Linux, WSL). The Python programs that need a simulation call
  ngspice through `spice/spice.py`.

## Installing a simulator

- **LTspice (Windows or macOS):** free from `analog.com/ltspice` (the book used 26.0.2). *File >
  Open*, choose a `.cir` file, then *Run*; click on a node or a part to plot its voltage or
  current. LTspice can open every netlist here, but the Python programs need ngspice.
- **ngspice in WSL or Linux:** `sudo apt install ngspice`. That is all.
- **ngspice without sudo** (how the book's own machine has it, kept inside the book's folder):

  ```
  mkdir -p tools/dl/ngspice && cd tools/dl/ngspice
  apt-get download ngspice libxft2
  for f in *.deb; do dpkg -x "$f" ../../ngspice; done
  ```

  then point its start-up script at the local code models:
  `sed -i "s#/usr/lib/x86_64-linux-gnu/ngspice#$PWD/../../ngspice/usr/lib/x86_64-linux-gnu/ngspice#" ../../ngspice/usr/share/ngspice/scripts/spinit`.
  `spice/spice.py` finds it there by itself (it sets `LD_LIBRARY_PATH` and `SPICE_SCRIPTS`);
  or set `NGSPICE=/path/to/ngspice` to use another copy. `tools/ngspice/` is not kept in git.

## Run order

The programs are independent; this order follows the chapter.

1. `circuit/power_path.py` — KVL and KCL on RD-2's power path, sag and brown-outs, the 5 V budget
   (11.1, Worked examples 11.1 to 11.3).
2. `mosfet/mosfet.py` — the pump switch and flyback diode, the ngspice switching edges, ESC leg
   losses against PWM frequency (11.2, Worked examples 11.4, 11.5).
3. `sensing/sensing.py` — divider, shunt and amplifier, op-amp bandwidth, aliasing (11.3, Worked
   examples 11.6 to 11.8).
4. `regulators/regulators.py` — LDO against buck, BEC 2's design and losses, the LM2596 model
   (11.4, Worked examples 11.9 to 11.11).
5. `grounding/grounding.py` — ground offsets, the ESC ground loop, capacitor impedance, the ESC
   input in ngspice (11.5, Worked examples 11.12, 11.13).
6. `wiring/wiring.py` — wire table and temperatures, the battery-lead choice, connector heating
   and pin run-away, the plug-in spark, the soldering heat estimate (11.6, 11.7, Worked examples
   11.14 to 11.16).
7. `lab/buck_lab.py` — Lab 11.1 (about 30 s).
8. The book's figures: `tools/build.sh figures 11` (runs `figures/src/ch11/make_ch11.py`).

| Program | What it does | Book |
|---|---|---|
| `elec.py` | Shared numbers: copper, AWG, RD-2's battery and currents, the power path, the 5 V budget | all |
| `circuit/power_path.py` | Drops, losses, KCL at the PDB, sag at a punch, a 1S drone's brown-out | 11.1 |
| `mosfet/mosfet.py` | AO3400A at 3.3 V, inductive kick, ngspice edges (`spice/mosfet_switch.cir`), ESC leg losses | 11.2 |
| `sensing/sensing.py` | `divider()`, `rc_gain()`, `alias()`, `sampled_current()` | 11.3 |
| `regulators/buck_model.py` | `Buck`: an exact piecewise-linear model of a buck converter with its losses | 11.4, Lab 11.1 |
| `regulators/regulators.py` | `ldo_loss()`, `buck_design()`, BEC 2, the LM2596 module | 11.4 |
| `grounding/grounding.py` | Ground offsets, ground loop, `z_cap()`, `esc_input_cases()` (`spice/esc_input.cir`) | 11.5 |
| `wiring/wiring.py` | AWG table, `wire_temp()`, lead choice, XT60 heating, `pin_runaway()`, `rlc_step()` (`spice/inrush.cir`), solder heat | 11.6, 11.7 |
| `spice/spice.py` | `run(netlist, vectors, params, tran)`: runs ngspice in batch mode and returns the waveforms | 11.8 |
| `lab/buck_lab.py` | Lab 11.1: ngspice, the Python model and your measurements side by side | Lab 11.1 |

## Lab 11.1: what to buy (prices in 2026, approximate)

| Item | Price |
|---|---|
| LM2596 buck module (input 4.5–40 V, adjustable output) | ₹80–150 |
| 12 V, 2 A adapter with bare leads, or a charged 3S pack | ₹250–400 |
| Digital multimeter with a 10 A range | ₹600–1,500 |
| 4 × 10 Ω, 10 W wire-wound resistors | about ₹30 each |
| Crocodile-clip leads, a ceramic tile for the hot resistors | ₹100 |
| Optional: an oscilloscope (college lab or maker space) | — |

Copy `lab/measurements_template.csv` to `lab/my_measurements.csv`, fill in one row per load
(`vin_V,iin_A,vout_V,iout_A,vpp_mV`; lines starting with `#` are ignored), and run
`python3 labs/ch11/lab/buck_lab.py` again: your numbers print beside the predictions.

## Notes

- The SPICE switch in `buck.cir` is ideal (no switching loss) and its controller draws no current;
  the Python model's "all losses" column adds both, and is the prediction for the bench. Real
  LM2596 modules often have smaller inductors and capacitors than the datasheet design, and some
  carry copied chips: expect your efficiency to be a few per cent lower, more at 3 A.
- `mosfet_switch.cir` uses a generic 40 V, 2 mΩ-class VDMOS model with small snubbers and the
  `gear` integration method; without them the stiff gate loop stops the simulation. The switching
  energies are integrals of `v(d) * i(vid)` over each edge.
- The wire temperatures assume silicone insulation 0.5 mm thick, emissivity 0.9, and a heat
  transfer coefficient of 10 W/m²K in still air and 50 W/m²K in a propeller's downwash.
- The pin run-away numbers (2 mΩ, 40 °C/W per pin) illustrate the mechanism; they are not the
  Sky Mantis connector's data.
- Nothing here writes outside `labs/ch11` (and `figures/out/ch11` when the figures are built).
