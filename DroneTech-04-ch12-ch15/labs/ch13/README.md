# Chapter 13 labs — Brushless Motors and ESCs

All programs are plain Python (NumPy, SciPy) and run in the `~/dt-venv` environment from
Chapter 3, from the book's folder, e.g. `python3 labs/ch13/model/curves.py`. Each writes its
tables to `labs/ch13/results/`, which the chapter's figures are drawn from.

`motor.py` holds the shared numbers and the motor model, and every program imports it. It in
turn imports four earlier chapters' labs, so keep the whole `labs/` folder together:

- `labs/ch07` — RD-2's 10 × 4.7 propeller (UIUC measured data): thrust and torque at any rpm;
- `labs/ch08` — RD-2's mass and hover numbers;
- `labs/ch11` — the ESC's MOSFETs and the wiring resistances;
- `labs/ch12` — the battery model (open-circuit voltage and resistance of RD-2's 4S pack).

## What is real and what is assumed

- **From the maker:** the T-Motor MN2212 V2.0 data (KV780 and KV920: resistance, no-load
  current, mass, current rating, and the two bench tables), read from T-Motor's store page.
- **From earlier chapters:** the propeller, the pack, the wiring and RD-2's mass.
- **Assumed, and measured later:** the winding inductance (30 µH line to line for a 900 KV
  2212 motor, scaled as 1/KV²; Lab 13.1 measures it), the motor's and ESC's thermal constants
  (chosen so that the motor just meets its maker's 13 A for 180 s; Chapter 14 measures them on
  the thrust stand), and the pole count of a rewound motor.
- **Simulated, not measured:** `lab/example_kv.csv` is made by `kv_lab.py` from a motor whose
  "true" values are known, with meter noise added. It shows what the analysis does; your own
  measurements replace it.

## Run order

The programs are independent; this order follows the chapter. All finish in a few seconds
except `drive/sim.py` (about 15 to 30 s).

1. `basics/kv_basics.py` — no-load speed and torque constant for any KV and pack; turns per
   tooth of a 2212 stator; the KV figure's table (13.1 to 13.3).
2. `model/curves.py` — torque-speed and efficiency at full duty; the efficiency map; RD-2's hover,
   40 A-cap and full-throttle points; where the hover power goes; the best-efficiency current
   (13.3).
3. `specsheet/spec_check.py` — four physics checks of the MN2212 page's bench tables and the
   voltage budget at full throttle (13.3).
4. `select/kv_select.py` — one stator wound for 560 to 1,040 KV on RD-2: hover, full throttle,
   thrust-to-weight, currents, and a 40 A battery-current cap; the real KV780 and KV920; 920 KV
   on 3S (13.3).
5. `drive/sim.py` — switch-level simulation of the inverter and motor: six-step and FOC at
   hover, the floating phase's back-EMF for sensorless timing, and torque at full duty with
   inductance and timing advance (13.4, 13.5, 13.8).
6. `dshot/dshot.py` — DShot frames and CRC, bit timing, bidirectional DShot's eRPM reply (GCR
   coding) and the notch frequencies (13.7).
7. `thermal/thermal.py` — winding, bell and ESC temperatures in hover and in climbs on a 40 °C
   day; time to 100 °C against current (13.8).
8. `lab/kv_lab.py` — Lab 13.1's analysis (13.9).

| Program | What it computes | Section |
|---|---|---|
| `motor.py` | Shared numbers; `Motor` (E, IR, commutation drop, losses); `system_point()` battery → ESC → motor → propeller | all |
| `basics/kv_basics.py` | No-load rpm, Kt, turns per tooth | 13.1–13.3 |
| `model/curves.py` | Curves, efficiency map, operating points, loss chain | 13.3 |
| `specsheet/spec_check.py` | Spec-sheet checks: V × I, T/rpm², P/rpm³, C_T, voltage budget | 13.3 |
| `select/kv_select.py` | KV sweep, 40 A cap, KV780 against KV920 | 13.3 |
| `drive/sim.py` | Inverter + motor at 0.25 µs steps: six-step, FOC, sensorless, advance | 13.4, 13.5, 13.8 |
| `dshot/dshot.py` | DShot frame, CRC, waveform, eRPM reply, GCR, notch frequencies | 13.7 |
| `thermal/thermal.py` | Two-node motor and one-node ESC thermal model, time limits | 13.8 |
| `lab/kv_lab.py` | Lab 13.1: KV (drill and spin), R, Io, L, the RD-2 hover point with your motor | 13.9 |

## Lab 13.1 in short

Fill a `measurements.csv` from your bench (the columns are in `kv_lab.py`'s header) and run

```
python3 labs/ch13/lab/kv_lab.py labs/ch13/lab/measurements.csv
```

Without an argument it analyses the simulated `example_kv.csv`. The RPM-telemetry part of the
lab uses a real flight controller and ESC (ArduPilot or PX4), not SITL: the simulator's
reported rpm is not computed from a motor model.
