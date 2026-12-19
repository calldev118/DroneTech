# Chapter 7 labs — Propeller and Rotor Aerodynamics

Everything runs in the `~/dt-venv` Python environment from Chapter 3 (NumPy, Matplotlib).
Activate it first: `source ~/dt-venv/bin/activate`. RD-2's numbers and the readers for the UIUC
data files live in one place, `rotor.py`.

## The data

The measurements are from the **UIUC Propeller Data Site** (M. S. Selig and students, University
of Illinois at Urbana-Champaign, https://m-selig.ae.illinois.edu/props/propDB.html), free for
study. Run `python3 data/get_uiuc.py` once: it downloads the 33 files this chapter uses into
`data/uiuc/` (geometry, static and forward-flight data). RD-2's reference propeller is the
**APC Slow Flyer 10 × 4.7** (`apcsf_10x4.7_*`).

## Programs

| Folder | What | Book |
|---|---|---|
| `rotor.py` | RD-2 constants; UIUC readers (`geometry`, `static`, `dynamic`); thrust and power at any rpm; rpm for a thrust; ideal power; figure of merit | all |
| `geometry/` | `geometry.py` — chord, blade angle, local pitch, twist and solidity of the 10 × 4.7 and 10 × 7; tip speed and Reynolds number in hover | 7.1, Worked example 7.1 |
| `momentum/` | `momentum.py` — actuator disk: induced velocity, pressures, wake, ideal power; climb and descent; propeller size; disk loading of real machines | 7.2, Worked examples 7.2–7.3 |
| `bemt/` | `polars.py` — E63 airfoil tables from XFOIL (Ncrit 9 and 5, cached in `results/`); `bemt.py` — blade element momentum theory with Prandtl tip loss, one-point calibration, comparison with the data; `airfoils/e63.dat` | 7.3, Worked examples 7.4–7.5 |
| `coefficients/` | `coeffs.py` — RD-2's hover from the measured data, R4 corner, Leh, 2.0 kg, T/W 2; fan laws; five propellers for the same thrust; blade count; forward flight; RD-3's cruise propeller | 7.2, 7.4, Worked examples 7.3, 7.6, 7.7 |
| `noise/` | `noise.py` — tip speed, tip Mach number, blade-passing frequency, A-weighting, adding sources, distance and the U⁶ rule | 7.5, Worked example 7.8 |
| `yaw/` | `yaw_torque.py` — moment ratio c = Q/T from the data, mixer yaw column, roll and yaw authority, motor out | 7.6, Worked example 7.9 |
| `effects/` | `effects.py` — ground effect, Glauert's forward-flight inflow, vortex ring limits and autopilot defaults, downwash on the arms | 7.7, Worked example 7.10 |
| `configs/` | `configs.py` — quad, flat octocopter and X8 by momentum theory; the ideal ducted rotor | 7.8, Worked example 7.11 |
| `balance/` | `balance.py` — imbalance force, its growth with rpm, ISO 1940 balance grades | 7.9, Worked example 7.12 |
| `lab/` | **Lab 7.1:** `hover_power.py` — RD-2's hover power by momentum theory, BEMT and the measurements; writes `results/lab71.csv` | Lab 7.1 |

## Quick start

```bash
source ~/dt-venv/bin/activate
cd ~/DroneTech/labs/ch07
python3 data/get_uiuc.py            # once
python3 geometry/geometry.py
python3 momentum/momentum.py
python3 coefficients/coeffs.py      # Worked examples 7.3, 7.6, 7.7
python3 bemt/bemt.py                # about 20 s
python3 lab/hover_power.py          # Lab 7.1
```

## XFOIL

The BEMT airfoil tables are already in `results/e63_table_n5.csv` and `results/e63_table_n9.csv`,
so nothing else is needed to run the chapter. To rebuild them (or to make tables for another
airfoil), `bemt/polars.py` uses the XFOIL wrapper of Chapter 6, `labs/ch06/xfoil/xfoilrun.py`;
install XFOIL as described in `labs/ch06/README.md`. Delete a table file to force a rebuild
(a few minutes).

## Notes

- The real section of the APC 10 × 4.7 is not published; the E63 is a stand-in. That, more than
  the theory, sets how well BEMT can match the data (Worked example 7.5).
- The calibrated model (+1.0° on every blade angle, section drag × 1.47) is tuned at 5,000 rpm, so
  it is not an independent check at that point.
- RD-3's cruise point uses the measured forward-flight run whose rpm is closest to the answer; the
  tunnel's top speed limits the advance ratio of the high-rpm runs.
