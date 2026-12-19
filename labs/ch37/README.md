# Chapter 37 labs: VTOL, helicopters and special configurations

These labs look at aircraft that hover in ways other than a plain multirotor, and turn RD-3,
the 2 m mapping aircraft of Chapter 36, into the quadplane RD-3Q. Lab 37.1 mixes a 120°
swashplate, simulates a flapping blade, codes Johnson's vortex ring state model (NASA/TP-
2005-213477) and finds the dangerous descent rates of five rotorcraft and a paper spinner.
Lab 37.2 sizes RD-3Q's lift system (propellers, motors at three charge levels, booms, drag,
endurance) and compares four VTOL layouts. Lab 37.3 follows a forward transition, a
back-transition and a tilt-rotor's corridor from the forces. Lab 37.4 flies RD-3Q in
ArduPlane SITL: two mission plans, a hover in a side wind with weathervaning and with canted
motors, and a cruise-motor failure. Lab 37.5 models coaxial rotors, a tricopter's yaw, the
control authority of six heavy-lift layouts after a motor failure, and a tether's power
line. Lab 37.6 scales a multirotor from 51 g to 15 kg and compares batteries, hydrogen,
petrol and the sun. `check_tools.py` checks the numbers the text uses against
`sources/web-facts.md` and against the labs (112 checks).

## Software

| What | Where |
|---|---|
| ArduPlane 4.7.3 SITL | `tools/sitl/ardupilot` (Chapter 23), `build/sitl/bin/arduplane` |
| Python 3.13, NumPy 2.5.5, SciPy 1.18.1, pymavlink | `tools/sitl/venv` |
| NumPy 2.5.5, SciPy 1.18.1, Matplotlib 3.11.2 | `tools/venv` |

None of `tools/` is in git. SITL runs under `nice -n 15` at 6 times real speed with SITL's
built-in `quadplane` model. Run files and logs go to `tools/sitl/run-ch37` (not in git;
delete it to save space). `sitl37.py` writes RD-3Q's lift frame (`rd3q.json`: motor
positions and spins, thrust curve, hover throttle, current, inertia; RD-3's coefficients
from Lab 36.2 scaled for SITL's one-mass model) and sets the parameter list of the design
log (R243 to R250).

## Run (from the book's root folder; `P=tools/sitl/venv/bin/python`, `V=tools/venv/bin/python`)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 37.1 | `$V labs/ch37/rotor_lab.py` | 2 s | `results/rotor.json`, `rotor.npz` |
| 37.2 | `$V labs/ch37/rd3q_sizing.py` | 5 s | `results/sizing.json`, `sizing.npz` |
| 37.3 | `$V labs/ch37/transition_lab.py` (after 37.2) | 2 s | `results/transition.json`, `transition.npz` |
| 37.4 | `$P labs/ch37/qsitl_lab.py` (after 37.2) | 4 min | `results/qsitl.json`, `qsitl_*.npz` |
| 37.5 | `$V labs/ch37/multi_lab.py` | 5 s | `results/multi.json` |
| 37.6 | `$V labs/ch37/energy_lab.py` | 2 s | `results/energy.json`, `energy.npz` |
| checks | `$V labs/ch37/check_tools.py` | 1 s | prints 112 checks |

`qsitl_lab.py --reanalyse` recomputes the statistics from the saved runs; `--only NAME`
(good, poor, vane, vane_cant3, motor) re-flies one run. Values marked ASSUMED (the lift
motors', ESCs' and booms' masses, the drag of the stopped lift system, the boom's modulus,
the layouts' masses and drags, the induced-power factor, the tail rotor's share, the
figure of merit at low Reynolds number, the fuel-cell, generator and solar-cell figures, the
tether's insulation) are marked where they are set; change them when you have real numbers.

## Files

| File | What it is |
|---|---|
| `rd3q.py` | RD-3Q's numbers: lift motors and propellers, boom positions, parts, mass, CG, inertia, drag |
| `sitl37.py` | ArduPlane SITL helper for RD-3Q: lift frame (with optional motor cant) and parameters |
| `rotor_lab.py` ... `energy_lab.py` | Labs 37.1 to 37.6 (`rd3q_sizing.py` is Lab 37.2, `qsitl_lab.py` Lab 37.4, `multi_lab.py` Lab 37.5) |
| `check_tools.py` | Section 37.9: the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web or the autopilot source, with its quotation |

## Results on the book's server (Intel Xeon 2.2 GHz)

| Lab | Result |
|---|---|
| 37.1 | CCPM 2° forward (10, 7, 7); teetering blade lags 90°, coning 4.18°; RD-3Q rough from 1.60 m/s, unstable 3.48–10.44 m/s; paper spinner 0.68 m/s; one big rotor 0.69 of four small ones' power |
| 37.2 | RD-3Q 4.146 kg (+958 g); 13 × 6.5 E, 800 KV: T/W 1.82 at 20 % charge; front boom 69 Hz inside the 67–126 Hz band; 103.4 W and 80.7 min at 16 m/s (RD-3 v2 134 min) |
| 37.3 | Transition 9.6 s, 115 m, 0.91 Wh; lift rotors 72 W at 14 m/s; back-transition 64 m at 2 m/s², 488 m by drag; tilt-rotor fully forward from 10.5 m/s |
| 37.4 | VTOL energy 8.0 Wh (good plan) against 13.9 Wh; weathervaning ends rocking in a side wind; cant 3° holds 62° off the wind at 468 W; home on lift motors from 974 m with 13.2 + 5.8 Wh |
| 37.5 | Coaxial pair 1.35 × two rotors; tricopter yaw 9.1 × a quad's; after one failure, octo positive from T/W 1.45, X8 1.95, Y6 2.9, quad and PNPNPN never; tether 400 V 2.2 kg |
| 37.6 | Half-size RD-2 hovers 1.15 × longer (1.41 at the same FM); hydrogen beats batteries after 0.65 h at 1.5 kW; sun on RD-3: 86.7 W at a June noon, 4.9 h alone |
