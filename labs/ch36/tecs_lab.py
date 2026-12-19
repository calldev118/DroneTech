"""Lab 36.5: RD-3 in ArduPlane SITL: catapult launch, TECS, L1 line tracking, auto landing.

    tools/sitl/venv/bin/python labs/ch36/tecs_lab.py         # about 6 minutes, 4 runs
    tools/sitl/venv/bin/python labs/ch36/tecs_lab.py --reanalyse   # statistics only
    tools/sitl/venv/bin/python labs/ch36/tecs_lab.py --tecs        # TECS tests only

Each run starts ArduPlane 4.7.3 SITL with Lab 36.2's RD-3 coefficients (sitl36.py) and
flies a mission from a catapult: SITL's -catapult launcher (15 m/s^2), held until the
airspeed reaches 20 m/s, then released. (SITL's ground model holds the pod level and
stops it rotating, and brakes it at 0.3 x speed per second, so the wing, rigged at 2 deg,
must lift the model at zero pitch: it needs 15.8 m/s and some margin. On the ground SITL
also resets the height every physics step but keeps the upward speed, up to 1 mm per step,
which lowers the wing's angle of attack and can hold the pod down; sitl36.py runs the
physics at 600 Hz to halve that, and a run whose pod is not 5 m up 10 s after the release
starts again. A real RD-3 leaves its launcher nose-up at 14 to 15 m/s, Lab 36.6. No result
is taken from SITL's launch.)
  run "tecs":   a straight leg north at 100 m; three climbs of 40 m and three descents,
                with TECS_SPDWEIGHT 0, 1 and 2. Height, airspeed, pitch and throttle, and
                the specific energies g h and V^2/2.
  runs "survey-17-150", "survey-12-150", "survey-17-450": a 4-line survey (lines 1,000 m
                long, 42.3 m apart, flown in the order 1, 3, 2, 4 so that no turn is
                tighter than 35 deg of bank, R178), wind 6 m/s from the west (across the
                lines), NAVL1_PERIOD 17 or 12, lead-in 150 or 450 m; then an automatic
                landing into wind with a flare. Cross-track error on the photo part of
                every line, bank, ground speed, and the touchdown.
Writes results/sitl_<run>.npz and results/sitl.json (Figures 36.12 and 36.13).
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sitl36 as P                                  # noqa: E402

MAV = P.MAV
OUT = HERE / "results"
SPACING, LINE, N0, E0 = 42.3, 1000.0, 300.0, 200.0
ORDER = (0, 2, 1, 3)                                # skip a line: turns of 42.3 m radius
WIND = 6.0
V_RELEASE = 20.0                                    # see the note above


class Relaunch(Exception):
    """SITL's ground model held the pod down after the release."""


def launch_and_go(s, items):
    r = P.gcs.upload(s.link, items)
    assert r["ok"], r
    s.mode("AUTO")
    s.arm()
    s.run_for(1.0)
    s.launch()                                      # catapult pushes at 15 m/s^2 ...
    s.run_until(lambda st: st["aspd"] >= V_RELEASE, 5.0)
    s.release()                                     # ... and lets go at V_RELEASE
    if not s.run_until(lambda st: st["h"] > 5.0, 10.0):
        raise Relaunch


def attempts(fn, *a):
    for k in range(1, 6):
        try:
            r = fn(*a)
            r["launch_attempts"] = k
            return r
        except Relaunch:
            print("  SITL held the pod on the ground; launching again")
    raise RuntimeError("no launch in 5 attempts")


def tecs_run():
    # ALT_SLOPE_MIN 0: without it ArduPlane spreads the climb to 100 m along the whole
    # 20 km leg (any change over 15 m), and the first test would start from 55 m
    with P.Plane("tecs", speedup=8, params=dict(ALT_SLOPE_MIN=0)) as s:
        s.ready(150)
        L = s.link
        items = [P.item(L, 0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
                 P.item(L, 1, MAV.MAV_CMD_NAV_TAKEOFF, 300, 0, 50, p=(12, 0, 0, 0)),
                 P.item(L, 2, MAV.MAV_CMD_NAV_WAYPOINT, 20000, 0, 100)]
        launch_and_go(s, items)
        s.run_until(lambda st: abs(st["h"] - 100) < 1 and abs(st["aspd"] - 16) < 0.5, 120)
        s.run_for(15)
        marks = []
        for w in (0.0, 1.0, 2.0):
            s.set_param("TECS_SPDWEIGHT", w)
            for alt in (140.0, 100.0):
                t0 = s.s["t"]
                s.command_int(MAV.MAV_CMD_DO_CHANGE_ALTITUDE, alt, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT)
                s.run_for(45)
                marks.append((w, alt, t0))
        T = s.table()
    np.savez_compressed(OUT / "sitl_tecs.npz", marks=np.array(marks), **T)
    res = {}
    for w, alt, t0 in marks:
        sel = (T["t"] >= t0) & (T["t"] < t0 + 45)
        h, v, thr, pit = T["h"][sel], T["aspd"][sel], T["thr"][sel], T["pitch"][sel]
        tt = T["t"][sel] - t0
        target = alt
        start = h[0]
        reach = np.where(np.abs(h - target) < 0.1 * abs(target - start))[0]
        res[f"w{w:.0f} to {alt:.0f}"] = dict(
            t90_s=round(float(tt[reach[0]]), 1) if len(reach) else None,
            v_min=round(float(v.min()), 2), v_max=round(float(v.max()), 2),
            climb_max=round(float(np.max(np.gradient(h, tt))), 2),
            sink_max=round(float(-np.min(np.gradient(h, tt))), 2),
            thr_max=round(float(thr.max())), thr_min=round(float(thr.min())),
            pitch_max=round(float(pit.max()), 1), pitch_min=round(float(pit.min()), 1),
            overshoot_m=round(float((h.max() - target) if target > start else (target - h.min())), 2))
    return res


def line_points(i, lead):
    e = E0 + SPACING * i
    north = ORDER.index(i) % 2 == 0
    if north:
        return (N0 - lead, e), (N0, e), (N0 + LINE, e)
    return (N0 + LINE + lead, e), (N0 + LINE, e), (N0, e)


def segments(lead):
    """Mission item (seq) flying the photo part of each line: items 0 to 3 are home,
    take-off and two transit points; each line adds lead-in, start and end."""
    return {6 + 3 * k: (i,) + line_points(i, lead)[1:] for k, i in enumerate(ORDER)}


def line_stats(T, lead):
    lines = {}
    for seq, (i, b, c) in segments(lead).items():
        sel = T["seq"] == seq
        n, e = T["n"][sel], T["e"][sel]
        dn, de = c[0] - b[0], c[1] - b[1]
        length = math.hypot(dn, de)
        along = ((n - b[0]) * dn + (e - b[1]) * de) / length
        cross = ((n - b[0]) * de - (e - b[1]) * dn) / length    # + = right of track
        ok = (along > 0) & (along < length)
        a_, x_ = along[ok], cross[ok]
        first = a_ < 100
        bank = np.abs(T["roll"][sel][ok])
        track = np.degrees(np.arctan2(T["ve"][sel][ok], T["vn"][sel][ok]))
        crab = (T["yaw"][sel][ok] - track + 180) % 360 - 180   # heading minus track
        off = np.abs(x_) > 2.0
        lines[f"line {i + 1}"] = dict(
            rms=round(float(np.sqrt(np.mean(x_ ** 2))), 2),
            max=round(float(np.max(np.abs(x_))), 2),
            first100_max=round(float(np.max(np.abs(x_[first]))), 2) if first.any() else None,
            within2_from=round(float(a_[np.where(off)[0].max()] if off.any() else 0.0)),
            gspd=round(float(np.mean(T["gspd"][sel][ok])), 2),
            crab_deg=round(float(np.mean(crab)), 1),
            bank_max=round(float(bank.max()), 1))
    return lines


def survey_run(name, period, lead):
    params = dict(NAVL1_PERIOD=period, SIM_WIND_DIR=270, SIM_WIND_SPD=WIND, WP_RADIUS=30)
    with P.Plane(name, speedup=8, params=params) as s:
        s.ready(150)
        L = s.link
        it = [P.item(L, 0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
              P.item(L, 1, MAV.MAV_CMD_NAV_TAKEOFF, 300, 0, 50, p=(12, 0, 0, 0)),
              P.item(L, 2, MAV.MAV_CMD_NAV_WAYPOINT, 900, -300, 120),
              P.item(L, 3, MAV.MAV_CMD_NAV_WAYPOINT, -300, -300, 120)]
        for i in ORDER:
            for pt in line_points(i, lead):
                it.append(P.item(L, len(it), MAV.MAV_CMD_NAV_WAYPOINT, pt[0], pt[1], 120))
        it.append(P.item(L, len(it), MAV.MAV_CMD_DO_LAND_START, 0, 0, 0))
        it.append(P.item(L, len(it), MAV.MAV_CMD_NAV_WAYPOINT, 0, 1400, 60))
        it.append(P.item(L, len(it), MAV.MAV_CMD_NAV_WAYPOINT, 0, 700, 30))
        it.append(P.item(L, len(it), MAV.MAV_CMD_NAV_LAND, 0, 0, 0))
        t_wall = time.time()
        launch_and_go(s, it)
        s.run_until(lambda st: st["t"] > 60 and not st["armed"], 1500)
        T = s.table()
        texts = list(s.texts)
    np.savez_compressed(OUT / f"sitl_{name}.npz", **T)
    lines = line_stats(T, lead)
    air = T["armed"] > 0
    t_air = T["t"][air]
    after_top = np.arange(len(T["t"])) > np.argmax(T["h"])
    down = np.where(after_top & air & (T["h"] < 0.3))[0]          # touchdown
    td = down[0] if len(down) else len(T["t"]) - 1
    stop = np.where(after_top & (T["gspd"] < 0.5))[0]
    land = dict(t_s=round(float(T["t"][td] - t_air[0]), 1),
                slide_m=round(float(np.hypot(T["n"][stop[0]] - T["n"][td], T["e"][stop[0]] - T["e"][td])), 1)
                if len(stop) else None,
                n=round(float(T["n"][td]), 1), e=round(float(T["e"][td]), 1),
                aspd=round(float(T["aspd"][td]), 2), gspd=round(float(T["gspd"][td]), 2),
                sink=round(float(T["vd"][td]), 2), pitch=round(float(T["pitch"][td]), 1))
    flare = [t for t, m in texts if "flare" in m.lower()]
    return dict(period=period, lead=lead, lines=lines, landing=land,
                flare_texts=[m for t, m in texts if "flare" in m.lower() or "Land" in m][:6],
                flight_s=round(float(t_air[-1] - t_air[0]), 1), wall_s=round(time.time() - t_wall, 1),
                takeoff=takeoff_stats(T), flare_t=flare[:2])


def takeoff_stats(T):
    air = np.where(T["armed"] > 0)[0]
    i0 = air[0]
    t = T["t"] - T["t"][i0]
    sel = (t >= 0) & (t < 20)
    v, h = T["aspd"][sel], T["h"][sel]
    move = np.where(T["gspd"][sel] > 3)[0]
    tl = t[sel][move[0]] if len(move) else 0.0
    after = t[sel] > tl + 0.5
    return dict(v_min_after_release=round(float(v[after][:60].min()), 2),
                h_min_after_release=round(float(h[after][:60].min()), 2),
                h_at_10s=round(float(np.interp(tl + 10, t[sel], h)), 1),
                v_at_10s=round(float(np.interp(tl + 10, t[sel], v)), 2))


def reanalyse():
    """Recompute the line statistics from the saved runs (no SITL)."""
    out = json.loads((OUT / "sitl.json").read_text())
    for name, r in out.items():
        if name.startswith("survey"):
            T = dict(np.load(OUT / f"sitl_{name}.npz"))
            r["lines"] = line_stats(T, r["lead"])
            print(name, json.dumps(r["lines"]))
    (OUT / "sitl.json").write_text(json.dumps(out, indent=1))


def main():
    if "--reanalyse" in sys.argv:
        return reanalyse()
    if "--tecs" in sys.argv:                        # redo only the TECS tests
        out = json.loads((OUT / "sitl.json").read_text())
        out["tecs"] = attempts(tecs_run)
        (OUT / "sitl.json").write_text(json.dumps(out, indent=1))
        return print(json.dumps(out["tecs"], indent=1))
    OUT.mkdir(exist_ok=True)
    out = {}
    print("THR_MAX", P.THR_MAX, "TKOFF_THR_MAX", P.TKOFF_THR)
    out["tecs"] = attempts(tecs_run)
    for k, v in out["tecs"].items():
        print("tecs", k, v)
    for name, period, lead in (("survey-17-150", 17, 150), ("survey-12-150", 12, 150),
                               ("survey-17-450", 17, 450)):
        r = attempts(survey_run, name, period, lead)
        out[name] = r
        print(name, json.dumps(r))
    (OUT / "sitl.json").write_text(json.dumps(out, indent=1))
    print("wrote results/sitl.json")


if __name__ == "__main__":
    main()
