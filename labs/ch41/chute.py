"""Lab 41.4: a parachute for RD-2. When does it fire, and how high must the drone be?

Part 1 (SITL). RD-2 hovers in ArduCopter 4.7.3 SITL with a parachute set up as a servo
(CHUTE_ENABLED 1, CHUTE_TYPE 10 on output 9, SERVO9_FUNCTION 27) and the simulator's
parachute sensor on that output (SIM_PARA_ENABLE 1, SIM_PARA_PIN 9). Then motor 1 stops
dead (SIM_ENGINE_FAIL 1, SIM_ENGINE_MUL 0), as in Lab 40.4. Three triggers are compared:
    auto  the autopilot's own rule (crash_check.cpp): attitude error over 30 degrees for
          1 s while the barometer says it is falling, first seen above CHUTE_ALT_MIN;
          flown six times, and three more times at a 250 Hz main loop (SCHED_LOOP_RATE);
    sink  the sink-rate rule: faster than CHUTE_CRT_SINK (here 4 m/s) for 1 s;
    fast  a companion computer that watches ESC rpm (R140: a stopped motor is seen within
          50 ms) and sends MAV_CMD_DO_PARACHUTE (release) 0.1 s after the fault.
Either way the autopilot first stops the motors (so the lines cannot wrap round a
propeller), waits CHUTE_DELAY_MS (500 ms), and then moves the servo. The simulator
only reports the servo ("BANG! Parachute deployed"); it has no canopy, so the drone
falls on and the true height and speed at each moment are recorded.

Part 1b (replica). The auto rule's counter, copied line for line into Python and fed a
barometer that is read 10 times a second (update_altitude, 10 Hz) while the rule runs
on every main loop (400 or 250 Hz), shows why the auto rule fired in some runs only.

Part 2 (model). From the moment the hatch opens, a canopy is added in Python: its drag
area grows from the body's to the full canopy's over the opening time, then the drone
sinks at its terminal speed. The canopy is sized like Chapter 36's (round, Cd 1.5 on its
flat area, ASSUMED). The opening time of a small canopy is ASSUMED (0.5, 1.0, 1.5 s);
measure it with drop tests (R-row in the design log).

    nice -n 15 tools/sitl/venv/bin/python labs/ch41/chute.py           # both parts
    nice -n 15 tools/sitl/venv/bin/python labs/ch41/chute.py --model   # part 2 only

Writes results/chute.json and results/chute_series.npz.
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
G, RHO = 9.81, 1.225
MASS = 1.9016                  # kg, RD-2 all-up (R224, mass budget v4)
CD_CANOPY = 1.5                # on the flat area, as Chapter 36 (ASSUMED)
FAA_CAT2_J = 11 * 1.355818     # 11 ft-lb (14 CFR 107.120(a)(1)) in joules
CHUTE = dict(CHUTE_ENABLED=1, CHUTE_TYPE=10, SERVO9_FUNCTION=27, CHUTE_ALT_MIN=10,
             CHUTE_DELAY_MS=500, SIM_PARA_ENABLE=1, SIM_PARA_PIN=9)
# (trigger, height m, hover s before the fault, extra parameters)
CASES = ([("auto", 40.0, 5.0 + 0.37 * i, {}) for i in range(6)]
         + [("auto250", 40.0, 5.0 + 0.37 * i, dict(SCHED_LOOP_RATE=250)) for i in range(3)]
         + [("sink", 40.0, 5.0 + 0.37 * i, dict(CHUTE_CRT_SINK=4)) for i in range(3)]
         + [("fast", 40.0, 5.0 + 0.37 * i, {}) for i in range(2)] + [("fast", 20.0, 5.0, {})])


# ---------------------------------------------------------------- part 1: SITL
def fly(trigger, h, hover=5.0, extra=None, k=0):
    sys.path.insert(0, str(HERE))
    import fly41
    f = fly41.Flight(f"chute_{trigger}_{h:.0f}_{k}", params=dict(CHUTE, **(extra or {})),
                     fast_log=False)
    try:
        f.start()
        f.ready()
        f.takeoff(h)
        f.run_for(hover)
        t0 = f.s["t"]
        f.set(SIM_ENGINE_FAIL=1, SIM_ENGINE_MUL=0.0)
        if trigger == "fast":
            f.run_for(0.1)
            f.command(fly41.MAV.MAV_CMD_DO_PARACHUTE, fly41.MAV.PARACHUTE_RELEASE)
        f.run_until(lambda s: any("Hit ground" in x for _, x in f.texts_after(t0)), 20.0)
        f.run_for(1.0)
    finally:
        f.stop()
    tr = np.array(f.truth)
    tr = tr[tr[:, 0] >= t0 - 1.0]
    return t0, tr, f.texts_after(t0)


def when(texts, word):
    return next((t for t, x in texts if word in x), None)


def state_at(tr, t0, dt):
    """True height and sink speed dt seconds after the fault (interpolated)."""
    t = tr[:, 0] - t0
    return float(np.interp(dt, t, tr[:, 1])), float(np.interp(dt, t, tr[:, 2]))


def sitl_part():
    runs, series = [], {}
    for k, (trig, h, hover, extra) in enumerate(CASES):
        t0, tr, texts = fly(trig, h, hover, extra, k)
        rel, bang = when(texts, "Parachute: Released"), when(texts, "BANG")
        hit = next((x for _, x in texts if "Hit ground" in x), "")
        m = re.search(r"([0-9.]+) m/s", hit)
        r = dict(trigger=trig, h0=h, run=k, h_fault=round(state_at(tr, t0, 0.0)[0], 2),
                 release_s=rel, bang_s=bang, hit_s=when(texts, "Hit ground"),
                 hit_speed=float(m.group(1)) if m else None,
                 texts=[f"{t} s {x}" for t, x in texts[:8]])
        if bang is not None:
            hb, vb = state_at(tr, t0, bang)
            r.update(h_bang=round(hb, 2), v_bang=round(vb, 2), drop_to_bang=round(h - hb, 2))
        runs.append(r)
        series[f"{trig}_{h:.0f}_{k}"] = np.column_stack([tr[:, 0] - t0, tr[:, 1], tr[:, 2]])
        print(trig, h, {q: r.get(q) for q in ("release_s", "bang_s", "h_bang", "v_bang",
                                              "hit_s", "hit_speed")}, flush=True)
    return runs, series


# ---------------------------------------------------------------- part 1b: replica
def replica(loop_hz, start_loop, baro_hz=10, sink=8.0, seconds=3.0):
    """Copter::parachute_check()'s counter (crash_check.cpp, 4.7.3) in Python. The attitude
    error is over 30 degrees from loop `start_loop` on; the drone falls at `sink` m/s; the
    barometer value the rule sees changes only when update_altitude runs (every
    loop_hz / baro_hz loops, after the rule in the same loop). Returns the release time
    after the loss of control began (s), or None."""
    every = loop_hz // baro_hz
    count, start, baro = 0, 0.0, 100.0
    for n in range(int(seconds * loop_hz)):
        if n >= start_loop:                  # error over 30 degrees from here on
            if count < loop_hz:
                count += 1
            if count == 1:
                start = baro
            elif baro >= start:
                count = 0
            elif count >= loop_hz:
                return round((n - start_loop) / loop_hz, 4)
        if n % every == 0:                   # the 10 Hz task, after the rule
            baro = 100.0 - sink * n / loop_hz
    return None


def replica_table():
    out = {}
    for hz in (400, 250):
        every = hz // 10
        t = [replica(hz, s0) for s0 in range(every)]
        fired = [x for x in t if x is not None]
        out[str(hz)] = dict(loops_per_baro=every, phases=every, fired=len(fired),
                            t_min=min(fired) if fired else None,
                            t_max=max(fired) if fired else None)
    return out


# ---------------------------------------------------------------- part 2: canopy
def canopy_area(v_sink, mass=MASS, cd=CD_CANOPY):
    """Flat area (m^2) and diameter (m) that sink at v_sink: m g = 0.5 rho v^2 Cd A."""
    a = 2 * mass * G / (RHO * cd * v_sink ** 2)
    return a, math.sqrt(4 * a / math.pi)


def body_cda(series):
    """The falling body's drag area, fitted to the simulator's free fall after the
    motors stop: dv/dt = g - (rho CdA / 2m) v^2, least squares on the sink speed."""
    k_all = []
    for arr in series.values():
        t, h, v = arr.T
        sel = (t > 2.0) & (h > 1.0) & (v > 3.0)
        if sel.sum() < 10:
            continue
        a = np.gradient(v[sel], t[sel])
        k_all.append(float(np.sum((G - a) * v[sel] ** 2) / np.sum(v[sel] ** 4)))
    k = float(np.median(k_all)) if k_all else 0.0
    return k * 2 * MASS / RHO


def descend(h, v, cda_body, cda_canopy, t_open, dt=0.001):
    """From the hatch opening (height h, sink v): drag area ramps linearly to the canopy's
    in t_open seconds. Returns the time and speed at the ground."""
    t = 0.0
    while h > 0.0:
        cda = cda_body + (cda_canopy - cda_body) * min(t / t_open, 1.0)
        a = G - 0.5 * RHO * cda * v * abs(v) / MASS
        v += a * dt
        h -= v * dt
        t += dt
    return t, v


def min_height(drop, v_bang, cda_body, cda_canopy, t_open, v_ok):
    """Lowest failure height whose impact is at most v_ok (bisection on the height left
    at the hatch opening; the fall before it is taken from SITL)."""
    lo, hi = 0.0, 200.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if descend(mid, v_bang, cda_body, cda_canopy, t_open)[1] <= v_ok:
            hi = mid
        else:
            lo = mid
    return drop + hi


def model_part(runs, series):
    cda_b = body_cda(series) if series else 0.03
    a5, d5 = canopy_area(5.0)
    v_faa = math.sqrt(2 * FAA_CAT2_J / MASS)
    a_faa, d_faa = canopy_area(v_faa)
    out = dict(cda_body=round(cda_b, 4), mass=MASS,
               canopy_5ms=dict(area_m2=round(a5, 3), diameter_m=round(d5, 3),
                               impact_J=round(0.5 * MASS * 25, 1)),
               canopy_faa=dict(v_ms=round(v_faa, 2), area_m2=round(a_faa, 3),
                               diameter_m=round(d_faa, 3), limit_J=round(FAA_CAT2_J, 2)),
               free_fall_terminal=round(math.sqrt(2 * MASS * G / (RHO * cda_b)), 1))
    cda_c = CD_CANOPY * a5
    v_ok = 1.1 * 5.0
    mins = {}
    for trig in ("auto", "auto250", "sink", "fast"):
        r = [x for x in runs if x["trigger"] == trig and x.get("h_bang") is not None
             and x["h0"] == 40.0]
        if not r:
            continue
        drop = float(np.mean([x["drop_to_bang"] for x in r]))
        vb = float(np.mean([x["v_bang"] for x in r]))
        mins[trig] = dict(drop_to_bang=round(drop, 2), v_bang=round(vb, 2), **{
            f"t_open {t}": round(min_height(drop, vb, cda_b, cda_c, t, v_ok), 1)
            for t in (0.5, 1.0, 1.5)})
    out["min_height_5.5ms"] = mins
    # each SITL run with the canopy added (opening 1.0 s): what would it have hit at?
    for r in runs:
        if r.get("h_bang") is not None and r["h_bang"] > 0:
            t, v = descend(r["h_bang"], r["v_bang"], cda_b, cda_c, 1.0)
            r["with_canopy"] = dict(time_s=round(t, 2), impact_ms=round(v, 2),
                                    impact_J=round(0.5 * MASS * v * v, 1))
    return out


def main():
    if "--model" in sys.argv:
        old = json.loads((RES / "chute.json").read_text())
        runs = old["runs"]
        z = np.load(RES / "chute_series.npz")
        series = {k: z[k] for k in z.files}
    else:
        runs, series = sitl_part()
    model = model_part(runs, series)
    model["replica"] = replica_table()
    RES.mkdir(exist_ok=True)
    (RES / "chute.json").write_text(json.dumps(dict(runs=runs, model=model), indent=1))
    np.savez_compressed(RES / "chute_series.npz", **series)
    print(json.dumps(model, indent=1))


if __name__ == "__main__":
    main()
