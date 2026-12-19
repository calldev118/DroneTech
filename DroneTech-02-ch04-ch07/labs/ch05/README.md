# Chapter 5 labs — Physics and Mechanics for Flight Vehicles

Everything runs in the `~/dt-venv` Python environment from Chapter 3 (NumPy, SciPy, Matplotlib).
Activate it first: `source ~/dt-venv/bin/activate`. RD-2's numbers live in one place, `rd2.py`;
the parts list used for the centre of gravity and inertia is `inertia/rd2_parts.py`.

| Folder | What | Book |
|---|---|---|
| `newton/` | `forces.py` — hover and climb thrust, tilt to accelerate, drag and tilt in wind, the air thrown down by the rotors, landing impulse | 5.1, Worked example 5.1 |
| `energy/` | `energy_power.py` — the hover power chain (ideal → shaft → electrical), power = torque × speed, cost of a climb, kinetic energy | 5.2, Worked example 5.2 |
| `inertia/` | `rd2_parts.py` (RD-2 as 27 simple solids), `inertia_tensor.py` — CG, inertia tensor, principal axes, simulator defaults, angular acceleration, the "figure skater"; **Lab 5.1:** `bifilar.py` — bifilar pendulum: formula, exact large-angle simulation, phone-gyroscope data, error budget | 5.3, Worked examples 5.3–5.4, Lab 5.1 |
| `gyro/` | `gyro_torque.py` — moment ratio c = Q/T from momentum theory, yaw vs roll authority, propeller angular momentum and gyroscopic torque, spin-up "kick", helicopter tail rotor | 5.4, Worked example 5.5 |
| `cg/` | `cg.py` — CG from the parts, where to put the battery, motor thrust split and headroom for an off-centre CG, the pendulum myth | 5.5, Worked example 5.6 |
| `atmosphere/` | `isa.py` — standard atmosphere (same model as ArduPilot), humidity, density altitude for Indian places, RD-2 hover rpm/power/endurance, the R4 check, Ingenuity on Mars | 5.6, Worked example 5.7 |
| `vibration/` | `resonance.py` — mass–spring–damper and its RLC twin, propeller imbalance force, mount transmissibility, washing-machine spin-up, simulated IMU spectrum and ArduPilot's VIBE number | 5.7, Worked example 5.8 |
| `heat/` | `thermal.py` — lumped thermal model of the battery and a motor, convection, radiation, conduction, a parked drone in the sun | 5.8, Worked example 5.9 |
| `em/` | `em_demo.py` — wire field against the Earth's field and the heading error, twisted supply/return pair, motor Kt and back-EMF, motor vs battery current | 5.9, Worked example 5.10 |

## Quick start

```bash
source ~/dt-venv/bin/activate
cd ~/DroneTech/labs/ch05
python3 atmosphere/isa.py          # density altitude table and the R4 check
python3 inertia/inertia_tensor.py  # RD-2's inertia tensor
python3 inertia/bifilar.py         # Lab 5.1 demonstration
python3 gyro/gyro_torque.py
python3 vibration/resonance.py
```

## Lab 5.1 — measure a moment of inertia with a bifilar pendulum

You need: a hardbound book (or any flat, rigid object), two equal threads about 60 cm long,
a kitchen scale, a ruler, tape, a door frame or shelf to hang from, and a stopwatch (or a phone
with the free *phyphox* app, which records the phone's gyroscope).

1. Weigh the book. Measure its sides a and b. Its inertia about the vertical axis through its
   centre is m(a² + b²)/12 — the answer you are trying to reproduce.
2. Tape the two threads to the book, D = 20 cm apart and equally far from the centre, and hang it
   level with the threads vertical and parallel, length L = 60 cm.
3. Twist it by less than 10° about the vertical and let go. Time 20 full swings, three times.
4. `python3 inertia/bifilar.py --mass 1.012 --d 0.20 --length 0.60 --time 31.4 --swings 20`
   (put in your own numbers). Compare with step 1.
5. With phyphox: put the phone flat at the centre, record "Gyroscope (rotation rate)", export CSV,
   then `python3 inertia/bifilar.py --mass <book + phone> --d 0.20 --length 0.60 --csv <file>`.
   Subtract the phone's own inertia (printed by the demonstration).
6. Later (Chapter 14), do the same with RD-2 itself, once flat for Izz and once on its side for Ixx.

Expected from the demonstration (`python3 inertia/bifilar.py`): the book gives 1.570 s and
0.01033 kg·m²; the large-angle error is +0.4 % at 10°, +3.6 % at 30°; a stopwatch measurement
should land within about ±2 %.
