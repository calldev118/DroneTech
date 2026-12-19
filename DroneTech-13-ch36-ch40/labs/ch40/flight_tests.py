"""Lab 40.2: fly RD-2's test cards (Lab 40.1) in SITL and judge each one from its log.

Four simulated flights, one after another, in ArduCopter 4.7.3 SITL (fly40.Flight):

    A  cards T1 to T4 and T2's RTL: first hover at 2 m; Loiter, AltHold and Brake at
       10 m; speed steps 4 to 12 m/s; a 100 m square at 8 m/s and 30 m; RTL from 100 m
    B  card T5: the same drone in 8 m/s wind from the west with turbulence
       (SIM_WIND_SPD 8, SIM_WIND_DIR 270, SIM_WIND_TURB 2)
    C  card T6: 200 g more mass (the frame file's mass)
    D  card T7: hover at 10 m until the battery failsafe (20 % left) sends it home

Every number is then measured from the DataFlash log (and, where the truth is needed,
from the simulator's own position), compared with the card's prediction and band, and
marked PASS or FAIL. The speed steps also give the drag fit Chapter 24 asked for (rotor
drag mu and body C_D A from the lean at each speed).

    nice -n 15 tools/sitl/venv/bin/python labs/ch40/flight_tests.py
    nice -n 15 tools/sitl/venv/bin/python labs/ch40/flight_tests.py --read   # analyse again

About 6 minutes (10 times real time). Writes results/flight_tests.json and
results/flight_series.npz.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fly40                              # noqa: E402
import logread                            # noqa: E402
import test_cards as TC                   # noqa: E402

RES = HERE / "results"
LOGDIR = HERE.parents[1] / "tools" / "sitl" / "run-ch40" / "tests"
STEPS = [4, 6, 8, 10, 12]


def hold(f, seconds, vn=None, ve=0.0):
    """Run `seconds` of simulated time, streaming a velocity if one is given."""
    step = None if vn is None else (lambda t: f.velocity(vn, ve))
    f.run_for(seconds, step=step)


def flight_a():
    f = fly40.Flight("tests_a", fast_log=False)
    try:
        f.start()
        f.ready()
        f.takeoff(2.0)
        f.mark("T1 start")
        f.run_for(20.0)
        f.mark("T1 end")
        f.goto_wait(0, 0, 10)
        f.run_for(3.0)
        f.sticks = True                            # a pilot holding the sticks centred
        f.mode("LOITER")
        f.mark("Loiter")
        f.run_for(15.0)
        f.mode("ALT_HOLD")
        f.mark("AltHold")
        f.run_for(10.0)
        f.mode("GUIDED")
        hold(f, 8.0, vn=5.0)
        f.mode("BRAKE")
        f.mark("Brake")
        f.run_for(6.0)
        f.mode("GUIDED")
        f.goto_wait(0, 0, 10)
        sign = 1
        for v in STEPS:                            # speed up, hold 7 s steady, stop
            f.mark(f"T3 {v}")
            hold(f, v / 2.5 + 7.0, vn=sign * v)
            f.mark(f"T3 {v} end")
            hold(f, 6.0, vn=0.0)
            sign = -sign
        f.mark("T3 end")
        f.goto_wait(0, 0, 30)
        f.set(WP_SPD=8)
        f.mark("T4 start")
        for n, e in ((100, 0), (100, 100), (0, 100), (0, 0)):
            f.goto_wait(n, e, 30)
        f.mark("T4 end")
        f.goto_wait(100, 0, 30)
        f.mode("RTL")
        f.mark("RTL")
        f.run_until(lambda s: not s["armed"], 120)
        f.mark("disarmed")
        f.run_for(1.0)
    finally:
        f.stop()
    return f


def flight_b():
    """Wind as Chapter 31 validated it (R193): SITL's height profile off (SIM_WIND_T 1)
    and Dryden gusts for 8 m/s at the flight height, set every 0.1 s (wind_lab.Driver)."""
    sys.path.insert(0, str(HERE.parent / "ch31"))
    import wind_lab as W
    f = fly40.Flight("tests_b", fast_log=False,
                     params=dict(SIM_WIND_T=1, SIM_WIND_TC=0.1, SIM_WIND_SPD=0,
                                 SIM_WIND_DIR=270, SIM_WIND_DIR_Z=0, SIM_WIND_TURB=0))
    try:
        f.start()
        f.ready()
        f.takeoff(10.0)
        drv = W.Driver(f, 8.0, seed=40, from_deg=270.0, t_end=140.0)
        f.on_tick = drv
        f.run_for(10.0)                            # let the wind arrive
        f.sticks = True
        f.mode("LOITER")
        f.mark("T5 hold")
        f.run_for(30.0)
        f.mark("T5 legs")
        f.mode("GUIDED")
        hold(f, 20.0, vn=0.0, ve=-5.0)             # into the wind (it blows from the west)
        f.mark("T5 downwind")
        hold(f, 20.0, vn=0.0, ve=5.0)
        f.mark("T5 end")
        f.on_tick = None
        f.set(SIM_WIND_SPD=0)
        f.land_and_wait(90)
    finally:
        f.stop()
    return f


def flight_c():
    # SITL sizes the motors from the frame's mass (full thrust = m g / hoverThrOut) and
    # its power from refCurrent (power in proportion to thrust, SIM_Frame.cpp lines 612 to
    # 621). Same motors, more mass: scale mass, hoverThrOut and refCurrent together.
    import rd2_frame
    base = rd2_frame.frame_json()
    k = (TC.MASS + TC.PAYLOAD) / TC.MASS
    f = fly40.Flight("tests_c", fast_log=False,
                     frame=dict(mass=round(base["mass"] * k, 4),
                                hoverThrOut=round(base["hoverThrOut"] * k, 4),
                                refCurrent=round(base["refCurrent"] * k, 3)))
    try:
        f.start()
        f.ready()
        f.takeoff(10.0)
        f.mark("T6 start")
        f.run_for(20.0)
        f.mark("T6 end")
        f.land_and_wait(90)
    finally:
        f.stop()
    return f


def flight_d():
    f = fly40.Flight("tests_d", fast_log=False)
    try:
        f.start()
        f.ready()
        f.takeoff(10.0)
        f.mark("T7 start")
        f.run_until(lambda s: s["mode"] not in (4, -1), 40 * 60)   # until not Guided
        f.mark("failsafe")
        f.run_until(lambda s: not s["armed"], 180)
        f.mark("disarmed")
    finally:
        f.stop()
    return f


# ------------------------------------------------------------------ measuring
def at(marks, label):
    return dict((b, a) for a, b in marks)[label]


def win(d, t0, t1):
    i = (d["t"] >= t0) & (d["t"] <= t1)
    return {k: v[i] for k, v in d.items()}


def shares(o):
    """Each motor's thrust share (0..1) at each RCOU sample."""
    v = np.vectorize(TC.thrust_share)
    return np.vstack([v(o[f"C{i}"]) for i in range(1, 5)])


def power(b):
    return b["Volt"] * b["Curr"]


def judge(value, pred):
    v0, tol = pred
    return dict(measured=round(float(value), 3), predicted=v0, band=round(tol, 3),
                ok=bool(abs(value - v0) <= tol))


def cross_track(n, e, pts):
    out = []
    for x, y in zip(n, e):
        best = 1e9
        for (n1, e1), (n2, e2) in zip(pts[:-1], pts[1:]):
            dn, de = n2 - n1, e2 - e1
            u = max(0.0, min(1.0, ((x - n1) * dn + (y - e1) * de) / (dn * dn + de * de)))
            best = min(best, math.hypot(x - n1 - u * dn, y - e1 - u * de))
        out.append(best)
    return np.array(out)


def analyse_a(f, L, cards, series):
    res = {}
    mk = f.marks
    rows = f.table()
    # T1 first hover (skip the first 3 s of the hold)
    t0, t1 = at(mk, "T1 start") + 3, at(mk, "T1 end")
    c = win(L["CTUN"], t0, t1)
    b = win(L["BAT"], t0, t1)
    a = win(L["ATT"], t0, t1)
    v = win(L["VIBE"], t0, t1)
    p = cards["T1"]["predict"]
    noise = float(np.std(np.r_[a["Roll"] - a["DesRoll"], a["Pitch"] - a["DesPitch"]]))
    res["T1"] = {"hover throttle": judge(np.mean(c["ThO"]), p["hover throttle"]),
                 "hover power W": judge(np.mean(power(b)), p["hover power W"]),
                 "attitude noise deg": judge(noise, p["attitude noise deg"]),
                 "_extra": dict(learned_hover=round(float(c["ThH"][-1]), 3),
                                vibe=round(float(np.max([v["VibeX"], v["VibeY"],
                                                         v["VibeZ"]])), 1),
                                volts=round(float(np.mean(b["Volt"])), 2),
                                amps=round(float(np.mean(b["Curr"])), 2))}
    # T2 modes (truth from the simulator: rows n, e)
    p = cards["T2"]["predict"]
    tl = at(mk, "Loiter")
    r = (rows["t"] >= tl + 1) & (rows["t"] <= tl + 15)
    drift = float(np.max(np.hypot(rows["n"][r] - rows["n"][r][0],
                                  rows["e"][r] - rows["e"][r][0])))
    ta = at(mk, "AltHold")
    r = (rows["t"] >= ta + 1) & (rows["t"] <= ta + 10)
    herr = float(np.max(np.abs(-rows["ed"][r] - 10.0)))
    tb = at(mk, "Brake")
    r0 = int(np.argmin(np.abs(rows["t"] - tb)))
    r1 = (rows["t"] >= tb) & (rows["t"] <= tb + 6)
    stop = float(np.max(np.hypot(rows["n"][r1] - rows["n"][r0], rows["e"][r1] - rows["e"][r0])))
    land_err = float(math.hypot(rows["n"][-1], rows["e"][-1]))
    res["T2"] = {"Loiter drift m": judge(drift, p["Loiter drift m"]),
                 "AltHold height error m": judge(herr, p["AltHold height error m"]),
                 "Brake stop distance m": judge(stop, p["Brake stop distance m"]),
                 "RTL landing error m": judge(land_err, p["RTL landing error m"]),
                 "_extra": dict(rtl_s=round(at(mk, "disarmed") - at(mk, "RTL"), 1))}
    # T3 speed steps: lean (pitch) over the last 4 s of each step
    p = cards["T3"]["predict"]
    res["T3"], lean, spd, pw, top = {}, [], [], [], []
    for v in STEPS:
        t1 = at(mk, f"T3 {v} end")
        a = win(L["ATT"], t1 - 4, t1)
        g = win(L["GPS"], t1 - 4, t1)
        b = win(L["BAT"], t1 - 4, t1)
        o = win(L["RCOU"], t1 - 4, t1)
        th = float(np.mean(np.abs(a["Pitch"])))
        lean.append(th)
        spd.append(float(np.mean(g["Spd"])))
        pw.append(float(np.mean(power(b))))
        top.append(float(np.max(shares(o))))
        res["T3"][f"lean at {v} m/s deg"] = judge(th, p[f"lean at {v} m/s deg"])
    spd, lean = np.array(spd), np.array(lean)
    drag = TC.MASS * TC.G * np.tan(np.radians(lean))
    X = np.c_[TC.MASS * spd, 0.5 * TC.RHO * spd ** 2]
    mu, cda = np.linalg.lstsq(X, drag, rcond=None)[0]
    res["T3"]["_extra"] = dict(speed=[round(x, 2) for x in spd],
                               lean=[round(x, 2) for x in lean],
                               power=[round(x, 1) for x in pw],
                               top_share=[round(x, 3) for x in top],
                               fit_mu=round(float(mu), 4), fit_cda=round(float(cda), 4))
    series["t3_speed"], series["t3_lean"], series["t3_power"] = spd, lean, np.array(pw)
    # T4 the square: true track vs the planned lines
    p = cards["T4"]["predict"]
    t0, t1 = at(mk, "T4 start"), at(mk, "T4 end")
    r = (rows["t"] >= t0) & (rows["t"] <= t1)
    pts = [(0, 0), (100, 0), (100, 100), (0, 100), (0, 0)]
    xt = cross_track(rows["n"][r], rows["e"][r], pts)
    res["T4"] = {"cross-track rms m": judge(np.sqrt(np.mean(xt ** 2)), p["cross-track rms m"]),
                 "cross-track p95 m": judge(np.percentile(xt, 95), p["cross-track p95 m"])}
    b = win(L["BAT"], t0, t1)
    e_wh = float(np.trapezoid(power(b), b["t"]) / 3600)
    res["T4"]["_extra"] = dict(energy_wh=round(e_wh, 2), wh_per_km=round(e_wh / 0.4, 2),
                               t_s=round(t1 - t0, 1))
    series["t4_n"], series["t4_e"] = rows["n"][r], rows["e"][r]
    return res


def analyse_b(f, L, cards, series):
    mk, rows = f.marks, f.table()
    p = cards["T5"]["predict"]
    t0 = at(mk, "T5 hold") + 5
    t1 = at(mk, "T5 legs")
    r = (rows["t"] >= t0) & (rows["t"] <= t1)
    n0, e0 = np.mean(rows["n"][r]), np.mean(rows["e"][r])
    err = np.hypot(rows["n"][r] - n0, rows["e"][r] - e0)
    a = win(L["ATT"], t0, t1)
    lean = np.degrees(np.arccos(np.cos(np.radians(a["Roll"])) * np.cos(np.radians(a["Pitch"]))))
    o = win(L["RCOU"], t0, t1)
    top = float(np.max(shares(o)))
    res = {"hold error p95 m": judge(np.percentile(err, 95), p["hold error p95 m"]),
           "mean lean deg": judge(np.mean(lean), p["mean lean deg"]),
           "highest motor thrust share": judge(top, p["highest motor thrust share"])}
    legs = {}
    for lab, nxt in (("T5 legs", "T5 downwind"), ("T5 downwind", "T5 end")):
        u0, u1 = at(mk, lab) + 8, at(mk, nxt)
        b = win(L["BAT"], u0, u1)
        a = win(L["ATT"], u0, u1)
        tilt = np.degrees(np.arccos(np.cos(np.radians(a["Roll"]))
                                    * np.cos(np.radians(a["Pitch"]))))
        legs[lab] = dict(power=round(float(np.mean(power(b))), 1),
                         lean=round(float(np.mean(tilt)), 2))
    res["_extra"] = dict(max_lean=round(float(np.max(lean)), 1), legs=legs,
                         max_err=round(float(np.max(err)), 2))
    series["t5_n"], series["t5_e"] = rows["n"][r] - n0, rows["e"][r] - e0
    return res


def analyse_c(f, L, cards):
    mk = f.marks
    p = cards["T6"]["predict"]
    t0, t1 = at(mk, "T6 start") + 3, at(mk, "T6 end")
    b, c, o = win(L["BAT"], t0, t1), win(L["CTUN"], t0, t1), win(L["RCOU"], t0, t1)
    return {"hover power W": judge(np.mean(power(b)), p["hover power W"]),
            "hover throttle": judge(np.mean(c["ThO"]), p["hover throttle"]),
            "_extra": dict(top_share=round(float(np.max(shares(o))), 3))}


def analyse_d(f, L, cards, series):
    mk = f.marks
    p = cards["T7"]["predict"]
    t0, tfs = at(mk, "T7 start"), at(mk, "failsafe")
    b = L["BAT"]
    r = (b["t"] >= t0) & (b["t"] <= t0 + 600)                # the first 10 minutes
    rate = np.polyfit(b["t"][r] - t0, b["CurrTot"][r], 1)[0]  # mAh per second
    used0 = float(np.interp(t0, b["t"], b["CurrTot"]))
    t_pred = (0.8 * 8400 - used0) / rate / 60                 # minutes to 20 % left
    p10 = float(np.mean(power(win(b, t0, t0 + 600))))
    t_energy = TC.E_USABLE / p10 * 60                         # by energy instead
    t_real = (tfs - t0) / 60
    m_fs = float(np.interp(tfs, b["t"], b["CurrTot"]))
    res = {"minutes to 20 % reserve": judge(t_real, p["minutes to 20 % reserve"]),
           "_extra": dict(extrapolated_min=round(float(t_pred), 2),
                          energy_min=round(t_energy, 2), power_10min=round(p10, 1),
                          mah_at_failsafe=round(m_fs, 0),
                          volt_at_failsafe=round(float(np.interp(tfs, b["t"], b["Volt"])), 2),
                          texts=[x for _, x in f.texts if "attery" in x][:4])}
    k = b["t"] >= t0
    series["t7_t"] = (b["t"][k] - t0)[::10] / 60
    series["t7_v"], series["t7_mah"] = b["Volt"][k][::10], b["CurrTot"][k][::10]
    return res


class Replay:
    """A flight read back from disk (--read): its marks, texts and recorded rows."""

    def __init__(self, name):
        z = np.load(LOGDIR / f"{name}_rows.npz")
        self.rows = {k: z[k] for k in z.files}
        meta = json.loads((LOGDIR / f"{name}_meta.json").read_text())
        self.marks, self.texts = meta["marks"], meta["texts"]

    def table(self):
        return self.rows


def keep(f, name):
    np.savez_compressed(LOGDIR / f"{name}_rows.npz", **f.table())
    (LOGDIR / f"{name}_meta.json").write_text(json.dumps(dict(marks=f.marks, texts=f.texts)))


def main():
    RES.mkdir(exist_ok=True)
    LOGDIR.mkdir(parents=True, exist_ok=True)
    cs, _ = TC.cards()
    cards = {c["id"]: c for c in cs}
    out, series = {}, {}
    for name, fly in (("A", flight_a), ("B", flight_b), ("C", flight_c), ("D", flight_d)):
        if "--read" in sys.argv:                   # analyse the kept logs again
            f = Replay(name)
        else:
            f = fly()
            f.keep_log(LOGDIR / f"{name}.BIN")
            keep(f, name)
        L = logread.read(LOGDIR / f"{name}.BIN")
        out[f"marks_{name}"] = f.marks
        if name == "A":
            out.update(analyse_a(f, L, cards, series))
        elif name == "B":
            out["T5"] = analyse_b(f, L, cards, series)
        elif name == "C":
            out["T6"] = analyse_c(f, L, cards)
        else:
            out["T7"] = analyse_d(f, L, cards, series)
        print(name, "done", f.marks[-1])
    for cid in ("T1", "T2", "T3", "T4", "T5", "T6", "T7"):
        items = {k: v for k, v in out[cid].items() if not k.startswith("_")}
        out[cid]["_pass"] = all(v["ok"] for v in items.values())
        print(cid, "PASS" if out[cid]["_pass"] else "FAIL",
              {k: (v["measured"], v["predicted"]) for k, v in items.items()})
        print("    ", out[cid].get("_extra"))
    (RES / "flight_tests.json").write_text(json.dumps(out, indent=1, default=float))
    np.savez_compressed(RES / "flight_series.npz", **series)


if __name__ == "__main__":
    main()
