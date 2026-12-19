# Chapter 14 labs — Propulsion and Power System Design

All programs are plain Python (NumPy, SciPy) and run in the `~/dt-venv` environment from
Chapter 3, from the book's folder, e.g. `python3 labs/ch14/method/battery_choice.py`. Each
writes its tables to `labs/ch14/results/`, which the chapter's figures are drawn from.

`system.py` joins the whole propulsion and power chain and every program imports it. It in turn
imports five earlier chapters' labs, so keep the whole `labs/` folder together:

- `labs/ch07` — RD-2's 10 × 4.7 propeller (UIUC measured data): thrust and torque at any rpm;
- `labs/ch08` — air density, RD-2's mass and forward-flight power;
- `labs/ch11` — wire resistances and the shared wiring;
- `labs/ch12` — the battery model (open-circuit voltage, resistance, the equivalent circuit) and
  the Li-ion cell curve from PyBaMM (`results/ocv_nmc.csv`);
- `labs/ch13` — the MN2212 KV780 motor model, the ESC and the thermal model.

`system.chain()` is Chapter 13's `system_point()` made general: any pack, any air density, any
propeller scale. Run `python3 labs/ch14/system.py` first: it checks itself against Chapter 13's
hover and full-throttle numbers.

## What is real, what is assumed, what is simulated

- **From makers' datasheets:** Molicel P45B (4.5 Ah nominal, 45 A, 13.8 mΩ maximum, 70 g);
  Holybro PM02 V3 (ratings, divider and shunt scales); TI TPS54202 (ratings and thermal
  resistances); the published numbers of the DJI Mavic 3 Classic, DJI Agras T50, a 5-inch FPV
  quad and NASA's Ingenuity used in `calc/classes.py` (sources in the chapter's further reading).
- **Assumed, and measured later:** the P45B's resistance split in the model (9 + 3 mΩ), the
  usable capacity at RD-2's current (4.2 Ah), the pack's packaging mass (10 %) and the parallel
  lead (25 g); the camera and gimbal's 6 W; the end-of-life pack (80 % capacity, 1.5 × the
  resistance); the BEC's efficiency and inductor resistance; wire insulation mass; the fuse curve
  (illustrative, use your fuse's datasheet); the sunlight on RD-3's wing.
- **Simulated, not measured:** `results/example_sweep.csv` and `results/example_heat.csv` are
  made by `stand/stand_lab.py` from a propeller and motor whose "true" values are known, with
  meter noise added. They show what the analysis does; your own thrust-stand files replace them.

## Run order

The programs are independent once `system.py` works; this order follows the chapter. All
finish in a few seconds.

1. `system.py` — self-check against Chapter 13; the four battery options.
2. `mass/mass_spiral.py` — the mass spiral: all-up mass against endurance, LiPo and Li-ion,
   for a new design that scales and for RD-2's fixed frame (14.1).
3. `twr/thrust_budget.py` — thrust-to-weight from a full pack down to 20 % left in the R4
   corner and with an old pack; Leh (14.2).
4. `method/prop_size.py` — the propeller: hover time and tip gap for 7 to 13 inches (14.3).
5. `method/kv_check.py` — Chapter 13's KV choice repeated on the Li-ion pair (14.3).
6. `method/battery_choice.py` — LiPo 5.0 and 6.5 Ah, one and two 4S1P P45B packs: mass, hover
   time new, old, hot and high, cold; thrust-to-weight; current per cell (14.3).
7. `endurance/flight_time.py` — hover time against battery size; a 20-minute survey mission,
   phase by phase (14.4).
8. `calc/sensitivity.py` — the ladder of estimates through the book; one-at-a-time
   sensitivity (14.5).
9. `calc/classes.py` — power per newton against ideal induced velocity for five aircraft (14.5).
10. `stand/stand_lab.py` — Lab 14.1's analysis (14.6).
11. `power/distribution.py` — the power module, failsafe voltages, two packs in parallel, BEC 2's
    temperature, the harness (14.7).
12. `protect/protection.py` — plug-in surge and precharge; a fuse against a wire's heating (14.8).
13. `emi/spectrum.py` — the ESC's harmonic envelope against the radio bands (14.9).
14. `alt/alternatives.py` — a tether at four voltages, RD-3 on sunlight, energy per kilogram (14.10).

| Program | What it computes | Section |
|---|---|---|
| `system.py` | `Pack`, `PACKS`, `chain()`, `hover()`, `thrust_to_weight()`, `endurance()` | all |
| `mass/mass_spiral.py` | Mass spiral, runaway endurance, cobweb | 14.1 |
| `twr/thrust_budget.py` | T/W waterfall, Leh | 14.2 |
| `method/prop_size.py` | Diameter against hover time and tip gap | 14.3 |
| `method/kv_check.py` | KV sweep on Li-ion, with and without the 40 A cap | 14.3 |
| `method/battery_choice.py` | Four packs at five conditions | 14.3 |
| `endurance/flight_time.py` | Battery-size sweep, survey mission | 14.4 |
| `calc/sensitivity.py` | Estimate ladder, tornado | 14.5 |
| `calc/classes.py` | Mavic, Agras, FPV, Ingenuity, RD-2 | 14.5 |
| `stand/stand_lab.py` | Lab 14.1: C_T, C_P, FM, g/W, heat fits, feedback | 14.6 |
| `power/distribution.py` | PM02 V3, failsafes, parallel packs, TPS54202, harness | 14.7 |
| `protect/protection.py` | Precharge, fuse and wire curves, main path | 14.8 |
| `emi/spectrum.py` | Trapezoid harmonic envelope | 14.9 |
| `alt/alternatives.py` | Tether, solar, specific energy | 14.10 |

## Lab 14.1 file formats

`sweep.csv`: two comment lines with the air's pressure (from a barometer app or the nearest
airport's QNH corrected to your height) and temperature, then one row per throttle step, held
for 3 s and averaged over the last 2 s:

```
# pressure_kpa=90.9
# air_c=28.0
throttle_pct,thrust_g,torque_nmm,rpm,volts,amps
10,17.7,2.38,1121,15.969,0.053
...
```

Volts and amps are at the ESC's input. Stop at 90 % throttle or at the propeller's rated rpm,
whichever comes first.

`heat.csv`: one row every 5 s, starting cold; full power (or the 40 A cap's share, about
12.5–13.5 A) for 120 s, then the hover current for 240 s:

```
t_s,amps,rpm,t_winding_c,t_air_c
0,0,0,28.00,28.0
5,12.94,7649,36.60,28.0
...
```

Run `python3 labs/ch14/stand/stand_lab.py sweep.csv heat.csv`. Without files it makes and
analyses the simulated example.
