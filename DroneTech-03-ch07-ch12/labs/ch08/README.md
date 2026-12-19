# Chapter 8 labs — Flight Mechanics, Performance and Stability

Everything runs in the `~/dt-venv` Python environment from Chapter 3 (NumPy; Matplotlib for your
own plots). Activate it first: `source ~/dt-venv/bin/activate`, then run each program from its own
folder or from `labs/ch08`, e.g. `python3 performance/rd2_perf.py`.

The programs reuse earlier chapters' work: RD-2's measured propeller (APC Slow Flyer 10 × 4.7,
UIUC data) through `labs/ch07/rotor.py`, so run `python3 labs/ch07/data/get_uiuc.py` once if you
have not already; RD-3's drag polar from Chapter 6; RD-2's inertias from Chapter 5.

## Programs

| File or folder | What | Book |
|---|---|---|
| `flight.py` | Shared constants: air density, RD-2 (mass, arm, inertias, drag area, κ, efficiencies, battery) and RD-3 (wing, polar, propeller, provisional tail and fin, parts list with masses and positions) | all |
| `effectors/` | `effectors.py` — the quad X mixer; thrust, roll, pitch and yaw from a 10 % step and the accelerations they give | 8.1, Worked example 8.1 |
| `multirotor/` | `multirotor.py` — tilt and acceleration; steady flight against speed; top speed at a lean limit; holding position in wind; turns; one motor 1 % strong with no controller; rotor angular momentum and precession | 8.2, Worked examples 8.2–8.3 |
| `fixedwing/` | `fixedwing.py` — RD-3 in level flight, stall, climb at full power, glide in still air and in wind, turns at any bank | 8.3, Worked examples 8.4–8.5 |
| `performance/` | `rd2_perf.py` — **Lab 8.1:** the `Quad` class: profile power calibrated on the measured hover, Glauert inflow, the power curve, best speeds, speed to fly in a headwind, climb and top speed by power and by the propeller's thrust, four cases; writes `results/lab81.csv` and `results/rd2_power_curve.csv` | 8.4, 8.7, Worked examples 8.6, 8.8, 8.13, Lab 8.1 |
| | `rd3_perf.py` — RD-3's power curve, least-drag and least-power speeds, wind, out-and-back factor, crab angle, top speed, Leh | 8.4, Worked examples 8.7–8.8 |
| `stability/` | `static.py` — tail lift slope and downwash, neutral point, parts list, battery position for a static margin, inertia, trim, tail incidence, elevator against speed, fin volume | 8.5–8.6, Worked examples 8.10–8.11 |
| | `dynamic.py` — stability derivatives, the 4 × 4 longitudinal matrix (Nelson), short period and phugoid, the sweep of static margin, gust and speed responses (RK4) | 8.5–8.6, Worked example 8.9 |
| `envelope/` | `envelope.py` — RD-3's V–n lines, V_A, Pratt–Walker gust loads; RD-2's climb limit at full power, by power and by thrust | 8.7, Worked examples 8.12–8.13 |

The figures of the chapter are drawn by `figures/src/ch08/make_ch08.py`, which imports these
programs, so every curve in the book comes from the same code.

## Notes

- The multirotor power model is a standard momentum and blade-element estimate: κ, the profile
  drag factor 4.65 and the drag area of 0.05 m² (Chapter 4) are assumptions until Chapter 40
  measures RD-2's real power curve and drag area (`f = 2 W tan θ / (ρ V²)` from level legs).
- RD-2's thrust limit uses the measured C_T against advance ratio from the UIUC forward-flight run
  nearest the full rpm, extended along its last slope beyond the measured range; treat the climb
  and speed limits as ±10 %.
- `envelope.py` steps the airspeed in 0.5 m/s and prints the top level speed as "about 18.5";
  `rd2_perf.py` solves for it and gives 18.8 m/s, the value used in the book.
- RD-3's tail, fin and parts positions are provisional (Chapter 10 lays them out, Chapter 36 designs
  the control). Change them in `flight.py` and every program follows.
