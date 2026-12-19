"""Lab 37.4: RD-3Q flies in ArduPlane 4.7.3 SITL as a quadplane.

Run:  tools/sitl/venv/bin/python labs/ch37/qsitl_lab.py              (about 4 min)
      tools/sitl/venv/bin/python labs/ch37/qsitl_lab.py --reanalyse  (from saved runs)
      tools/sitl/venv/bin/python labs/ch37/qsitl_lab.py --only good   (one run, then
      reanalyse; names: good, poor, vane, vane_cant3, motor)

1. mission: VTOL take-off to 30 m, transition, two 1 km survey lines at 120 m, then a VTOL
   landing at home, in a 6 m/s wind from the west. Two plans: "good" makes the first leg
   straight into the wind and comes down to 40 m on a long leg on the wing (ArduPlane
   starts the VTOL landing approach at the height it has when the landing item begins);
   "poor" turns back downwind during the transition and lands from 120 m. Every phase is
   timed from the autopilot's own messages; its energy is the battery current x voltage.
2. vane: hover at 20 m in QLOITER, sticks centred, in an 8 m/s wind from the side (uniform
   with height), weathervaning off for 30 s, then on (Q_WVANE_GAIN 1): how far it leans,
   where its nose ends up and how often the lift motors hit a limit. vane_cant3 repeats
   the first half for 90 s with each lift motor canted 3 deg for more yaw authority.
3. motor: the cruise motor fails on the first line (THR_MAX 0 from then on). The pilot
   waits 15 s, switches to QLOITER, flies home in GUIDED on the lift motors
   (Q_GUIDED_MODE 1) and lands in QLAND. How long, and how much of the pack?
Runs live in tools/sitl/run-ch37; results/qsitl.json and results/qsitl_*.npz
(Worked examples 37.13 to 37.15, Figures 37.12 and 37.13).
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

import sitl37 as S

MAV = S.MAV
HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
SPACING, N_START, N_END, E_LINE = 84.6, 150.0, 1300.0, 300.0   # lines 1 and 3 of R235


def mission_items(L, plan="good"):
    """Survey lines 1 and 3 (R235's spacing) north of home; wind from the west."""
    first = (0, -500, 80) if plan == "good" else (-400, 300, 120)
    it = [S.item(L, 0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
          S.item(L, 1, MAV.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30),
          S.item(L, 2, MAV.MAV_CMD_NAV_WAYPOINT, *first),
          S.item(L, 3, MAV.MAV_CMD_NAV_WAYPOINT, N_START, E_LINE, 120),
          S.item(L, 4, MAV.MAV_CMD_NAV_WAYPOINT, N_END, E_LINE, 120),
          S.item(L, 5, MAV.MAV_CMD_NAV_WAYPOINT, N_END, E_LINE + SPACING, 120),
          S.item(L, 6, MAV.MAV_CMD_NAV_WAYPOINT, N_START, E_LINE + SPACING, 120)]
    if plan == "good":                  # down to 40 m on a long leg, then into the wind
        it.append(S.item(L, len(it), MAV.MAV_CMD_NAV_WAYPOINT, 0, 1500, 40))
        it.append(S.item(L, len(it), MAV.MAV_CMD_NAV_WAYPOINT, 0, 1100, 40))
    it.append(S.item(L, len(it), MAV.MAV_CMD_NAV_VTOL_LAND, 0, 0, 0))
    return it


def centred(s):
    """Sticks centred (RC override 1500 us on 1-4, resent every half second): in QLOITER
    the throttle stick commands climb rate, and SITL's idle stick would mean 'descend'."""
    last = [-1.0]

    def step(t):
        if t - last[0] >= 0.5:
            s.link.mav.rc_channels_override_send(1, 1, 1500, 1500, 1500, 1500, 0, 0, 0, 0)
            last[0] = t
    return step


MARKS = ("VTOLTakeoff", "Transition started", "Transition airspeed reached", "Transition done",
         "VTOL approach", "VTOL airbrake", "VTOL position1", "VTOL position2",
         "Land descend started", "Land final started", "Land complete", "Assist",
         "Hit ground")


def marks(texts):
    out = []
    for t, m in texts:
        for k in MARKS:
            if k in m:
                out.append((round(t, 2), m))
                break
    return out


def energy(T, a, b):
    """Wh from the pack between simulated times a and b (current x voltage)."""
    sel = (T["t"] >= a) & (T["t"] <= b)
    t, p = T["t"][sel], T["amp"][sel] * T["volt"][sel]
    return float(np.trapezoid(p, t) / 3600) if len(t) > 1 else 0.0


def stats(T, a, b):
    sel = (T["t"] >= a) & (T["t"] <= b)
    p = T["amp"][sel] * T["volt"][sel]
    return dict(s=round(b - a, 1), wh=round(energy(T, a, b), 2),
                w_mean=round(float(p.mean()), 0) if sel.any() else None,
                w_max=round(float(p.max()), 0) if sel.any() else None,
                h_min=round(float(T["h"][sel].min()), 1), h_max=round(float(T["h"][sel].max()), 1),
                aspd_max=round(float(T["aspd"][sel].max()), 1),
                pitch_min=round(float(T["pitch"][sel].min()), 1),
                pitch_max=round(float(T["pitch"][sel].max()), 1),
                roll_absmax=round(float(np.abs(T["roll"][sel]).max()), 1))


def first(mk, key, after=0.0):
    for t, m in mk:
        if key in m and t >= after:
            return t
    return None


def analyse_mission(T, mk):
    t_arm = float(T["t"][np.argmax(T["armed"] > 0)])
    t_tr0 = first(mk, "Transition started")
    t_tr1 = first(mk, "Transition airspeed reached")
    t_tr2 = first(mk, "Transition done")
    t_app = first(mk, "VTOL approach")
    t_brk = first(mk, "VTOL airbrake")
    t_p1 = first(mk, "VTOL position1")
    t_p2 = first(mk, "VTOL position2")
    t_ds = first(mk, "Land descend started")
    t_fn = first(mk, "Land final started")
    t_end = first(mk, "Land complete") or float(T["t"][-1])
    ph = {"take-off and climb to 30 m": stats(T, t_arm, t_tr0),
          "transition: wait for airspeed": stats(T, t_tr0, t_tr1),
          "transition: lift motors ramp down": stats(T, t_tr1, t_tr2),
          "fixed-wing flight": stats(T, t_tr2, t_brk),
          "airbrake (back-transition)": stats(T, t_brk, t_p1),
          "position 1 and 2": stats(T, t_p1, t_ds),
          "descend to 6 m": stats(T, t_ds, t_fn),
          "final 6 m": stats(T, t_fn, t_end)}
    vtol = sum(v["wh"] for k, v in ph.items() if k != "fixed-wing flight")
    sel = (T["t"] >= t_tr0) & (T["t"] <= t_tr2)
    n, e = T["n"][sel], T["e"][sel]
    dist = float(np.sum(np.hypot(np.diff(n), np.diff(e))))
    roll_tr = float(np.abs(T["roll"][sel]).max())
    aspd_at_roll = float(T["aspd"][sel][np.argmax(np.abs(T["roll"][sel]))])
    end = np.where(T["t"] >= t_end - 3)[0][0]
    td = dict(n=round(float(T["n"][end]), 2), e=round(float(T["e"][end]), 2),
              miss_m=round(float(math.hypot(T["n"][end], T["e"][end])), 2))
    sink = T["vd"][(T["t"] > t_fn) & (T["t"] < t_end - 1) & (T["h"] < 1.0)]
    td["sink_ms"] = round(float(sink.max()), 2) if len(sink) else None
    return dict(phases=ph, vtol_wh=round(vtol, 1), transition_m=round(dist, 0),
                transition_roll_max=round(roll_tr, 1), transition_aspd_at_roll=round(aspd_at_roll, 1),
                airbrake_h=round(float(T["h"][T["t"] >= t_brk][0]), 1),
                transition_s=round(t_tr2 - t_tr0, 1), approach_s=round(t_brk - t_app, 1),
                touchdown=td, flight_s=round(t_end - t_arm, 1),
                mah=round(float(T["mah"][-1]), 0))


def fly_mission(plan="good", wind=6.0):
    name = f"mission_{plan}"
    p = dict(SIM_WIND_DIR=270, SIM_WIND_SPD=wind, WP_RADIUS=30)
    with S.QPlane(name, params=p) as s:
        s.ready(150)
        r = S.gcs.upload(s.link, mission_items(s.link, plan))
        assert r["ok"], r
        s.mode("AUTO")
        s.arm()
        s.run_until(lambda st: st["t"] > 60 and not st["armed"], 900)
        T, mk = s.table(), marks(s.texts)
    np.savez_compressed(OUT / f"qsitl_{name}.npz", **T)
    return T, mk


def fly_vane(wind=8.0, cant=0.0):
    p = dict(SIM_WIND_DIR=90, SIM_WIND_SPD=wind, SIM_WIND_T=1, Q_WVANE_GAIN=0)
    name = "vane" if not cant else f"vane_cant{cant:.0f}"
    with S.QPlane(name, params=p, cant_deg=cant) as s:
        s.ready(150)
        L = s.link
        it = [S.item(L, 0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
              S.item(L, 1, MAV.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 20)]
        assert S.gcs.upload(L, it)["ok"]
        s.mode("AUTO")
        s.arm()
        s.run_until(lambda st: st["h"] > 19.5, 60)
        hold = centred(s)
        hold(-1.0)
        s.mode("QLOITER")
        t0 = s.s["t"]
        s.run_for(30, hold)
        if not cant:
            s.set_param("Q_WVANE_GAIN", 1)
        t1 = s.s["t"]
        s.run_for(60, hold)
        s.mode("QLAND")
        s.run_until(lambda st: not st["armed"], 120)
        T, mk = s.table(), marks(s.texts)
    np.savez_compressed(OUT / f"qsitl_{name}.npz", t_marks=np.array([t0, t1]), **T)
    return T, (t0, t1)


def analyse_vane(T, t0, t1):
    """Means and swings of roll, yaw and power; how often the lift motors sit at a limit."""
    def win(a, b):
        sel = (T["t"] >= a) & (T["t"] <= b)
        pw = np.vstack([T[k][sel] for k in ("s5", "s6", "s7", "s8")])
        sat = np.mean((pw <= 1155) | (pw >= 1940))
        return dict(roll=round(float(T["roll"][sel].mean()), 1),
                    roll_swing=round(float(np.ptp(T["roll"][sel])), 1),
                    yaw=round(float(T["yaw"][sel].mean()), 1),
                    yaw_swing=round(float(np.ptp(T["yaw"][sel])), 1),
                    w=round(float((T["amp"][sel] * T["volt"][sel]).mean()), 0),
                    at_limit=round(float(sat), 3))
    return dict(first=win(t0 + 10, t1), second=win(t1 + 40, t1 + 60))


def fly_motor_out(wind=6.0):
    p = dict(SIM_WIND_DIR=270, SIM_WIND_SPD=wind, WP_RADIUS=30, Q_GUIDED_MODE=1)
    with S.QPlane("motor", params=p) as s:
        s.ready(150)
        assert S.gcs.upload(s.link, mission_items(s.link, "good"))["ok"]
        s.mode("AUTO")
        s.arm()
        s.run_until(lambda st: st["seq"] == 4 and st["n"] > 700, 400)
        t_fail = s.s["t"]
        s.set_param("THR_MAX", 0)                       # the cruise motor stops
        s.run_for(15)
        t_pilot = s.s["t"]
        hold = centred(s)
        hold(-1.0)
        s.mode("QLOITER")
        s.run_for(15, hold)
        s.link.mav.rc_channels_override_send(1, 1, 0, 0, 0, 0, 0, 0, 0, 0)
        s.mode("GUIDED")
        lat, lon = S.P.latlon(0.0, 0.0)
        s.link.mav.command_int_send(1, 1, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                    MAV.MAV_CMD_DO_REPOSITION, 0, 0, -1, 0, 0, 0,
                                    int(lat * 1e7), int(lon * 1e7), 60.0)
        s.run_until(lambda st: math.hypot(st["n"], st["e"]) < 8 and abs(st["gspd"]) < 1.5, 600)
        t_home = s.s["t"]
        s.mode("QLAND")
        s.run_until(lambda st: not st["armed"], 200)
        T, mk = s.table(), marks(s.texts)
        texts = [(t, m) for t, m in s.texts if t >= t_fail - 1][:40]
    np.savez_compressed(OUT / "qsitl_motor.npz", t_marks=np.array([t_fail, t_pilot, t_home]), **T)
    return T, (t_fail, t_pilot, t_home), texts


def analyse_motor(T, t_fail, t_pilot, t_home):
    t_end = float(T["t"][np.where(T["armed"] > 0)[0][-1]])
    sel = (T["t"] >= t_fail) & (T["t"] <= t_pilot)
    d_home = float(np.hypot(T["n"][T["t"] >= t_pilot][0], T["e"][T["t"] >= t_pilot][0]))
    mah_fail = float(T["mah"][T["t"] >= t_fail][0])
    return dict(dist_home_m=round(d_home, 0),
                glide=dict(h_lost=round(float(T["h"][sel][0] - T["h"][sel].min()), 1),
                           aspd_min=round(float(T["aspd"][sel].min()), 1),
                           wh=round(energy(T, t_fail, t_pilot), 2)),
                return_=dict(s=round(t_home - t_pilot, 1), wh=round(energy(T, t_pilot, t_home), 1),
                             w_mean=round(energy(T, t_pilot, t_home) * 3600 / (t_home - t_pilot), 0)),
                land=dict(s=round(t_end - t_home, 1), wh=round(energy(T, t_home, t_end), 1)),
                mah_at_fail=round(mah_fail), mah_end=round(float(T["mah"][-1])))


def main():
    OUT.mkdir(exist_ok=True)
    t_wall = time.time()
    res = {}
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    if only:                                   # fly one run, then reanalyse everything
        saved = json.loads((OUT / "qsitl.json").read_text())
        if only in ("good", "poor"):
            _, mk = fly_mission(only)
            saved[f"mission_{only}"]["marks"] = mk
        elif only.startswith("vane"):
            fly_vane(cant=3.0 if only == "vane_cant3" else 0.0)
        else:
            _, _, texts = fly_motor_out()
            saved["motor"]["texts"] = texts
        (OUT / "qsitl.json").write_text(json.dumps(saved, indent=1))
        sys.argv.append("--reanalyse")
    if "--reanalyse" not in sys.argv:
        for plan in ("good", "poor"):
            T, mk = fly_mission(plan)
            res[f"mission_{plan}"] = analyse_mission(T, mk)
            res[f"mission_{plan}"]["marks"] = mk
            print(plan, json.dumps(res[f"mission_{plan}"])[:1500])
        T, (t0, t1) = fly_vane()
        res["vane"] = analyse_vane(T, t0, t1)
        print("vane", res["vane"])
        T, (t0, t1) = fly_vane(cant=3.0)
        res["vane_cant3"] = analyse_vane(T, t0, t1)
        print("vane_cant3", res["vane_cant3"])
        T, (a, b, c), texts = fly_motor_out()
        res["motor"] = analyse_motor(T, a, b, c)
        res["motor"]["texts"] = texts
        print("motor", json.dumps(res["motor"])[:1500])
    else:
        res = json.loads((OUT / "qsitl.json").read_text())
        for plan in ("good", "poor"):
            k = f"mission_{plan}"
            T = dict(np.load(OUT / f"qsitl_{k}.npz"))
            res[k].update(analyse_mission(T, [tuple(x) for x in res[k]["marks"]]))
        for k in ("vane", "vane_cant3"):
            V = dict(np.load(OUT / f"qsitl_{k}.npz"))
            res[k] = analyse_vane(V, *V["t_marks"])
        Mo = dict(np.load(OUT / "qsitl_motor.npz"))
        texts = res["motor"].get("texts")
        res["motor"] = analyse_motor(Mo, *Mo["t_marks"])
        res["motor"]["texts"] = texts
    res["model"] = S.frame_json()[1]
    res["wall_s"] = round(time.time() - t_wall)
    (OUT / "qsitl.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
