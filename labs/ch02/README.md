# Chapter 2 labs

| File | What it does | Book reference |
|---|---|---|
| `safety_numbers.py` | Short-circuit current and heating, battery energy and airline rules, propeller tip speeds, wind at flying height, camera ground sample distance | Worked examples 2.1–2.5 |
| `battery_log.py` + `battery_log.csv` | Checks every pack in your battery log and says OK, WATCH or RETIRE | Lab 2.1 |
| `checklists.md` | Printable checklists: charging, bench power-up, pre-flight, post-flight | Sections 2.2–2.5, Lab 2.1 |
| `sim_log.csv` | Log sheet for the 5-hour simulator plan | Lab 2.2 |

## Run

In WSL2 Ubuntu (set up in Chapter 3), or any computer with Python 3:

```
python3 labs/ch02/safety_numbers.py
python3 labs/ch02/battery_log.py
```

Both need only the Python standard library.

Expected output (`safety_numbers.py`, default inputs):

- short circuit: 840 A, 2,822 W in the spanner, 11,290 W in the pack, +21.7 K per second
- RD-2 pack: 74.0 Wh (266.4 kJ); 1C charge 5.0 A
- tip speeds: ceiling fan 79 km/h, mixer grinder 271 km/h, RD-2 hover 249 km/h,
  5-inch FPV 718 km/h
- wind: 4 m/s at 2 m becomes 7.18 m/s at 120 m; gusts stay below 8 m/s up to 24.3 m
- faces: 4.6 px at 120 m, 18.2 px at 30 m, 54.7 px at 10 m, 31.9 px at 120 m with 7× zoom

Expected output (`battery_log.py` on the sample log): RD2-A OK, RD2-B WATCH,
RD2-C RETIRE (weak cell, worn), RD2-D RETIRE (puffed), WHOOP-1 OK.

Replace the sample rows in `battery_log.csv` with your own packs. Measure the
resting voltage of each cell with the charger's cell display or a cell checker,
and the internal resistance with the charger's IR function, after the pack has
rested for an hour.
