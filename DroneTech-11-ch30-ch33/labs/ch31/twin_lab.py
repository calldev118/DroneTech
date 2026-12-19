"""Lab 31.6: a small digital twin of RD-2, fed by its own flight data.

    tools/sitl/venv/bin/python labs/ch31/twin_lab.py          # about 8 minutes
    tools/sitl/venv/bin/python labs/ch31/twin_lab.py --no-sitl  # part A only, seconds
    (add --batlog to read ArduPilot's battery log of the last flights again)

Here SITL plays the part of the real drone, and the twin is a set of small models that
are fitted only to what that "drone" logged, never to the simulator's settings.

Part A, drag. Lab 31.1 flew RD-2 at steady speeds in still air. At a steady speed the
thrust's horizontal part balances the drag, so D(v) = m g tan(lean). Fitting
D = a v + b v^2 gives the twin's drag. Validation on a different experiment: Lab 31.3's
GNSS-loss drift, flown again in the cheap model with the twin's drag instead of
Chapter 20's. Chapter 20's drag needed a correction factor k = 1.18; how close to 1 is
the twin?

Part B, the battery's health. The twin learns, from the full flight of Lab 31.1 with a
new 8.4 Ah pack, how the voltage at hover current falls with the charge used. Then the
"drone" flies with an aged pack of 7.0 Ah (ASSUMED: 83 % of new) but with RD-2's
parameters unchanged (BATT_CAPACITY 8,400). From the first 10 minutes of that flight the
twin estimates the pack's real capacity: same current, so the same voltage means the same
state of charge. Three SITL flights then check it: the aged pack with the old settings
(which failsafe acts, with how much charge truly left?) and with settings updated from
the twin's estimate. Writes results/twin.json and results/twin_series.npz.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
import rd2_frame as F                            # noqa: E402

RES = HERE / "results"
G = 9.80665
AGED_AH = 7.0
WINDOW_MIN = (2.0, 10.0)                         # minutes of the aged flight the twin uses


# ------------------------------------------------------------------ part A: drag
def drag_twin():
    m = json.loads((RES / "model.json").read_text())
    v = np.array([r["vn"] for r in m["sweep"]])
    lean = np.radians([r["lean_deg"] for r in m["sweep"]])
    lean0 = lean[0]                               # trim lean in calm hover: an offset
    d = F.RD.MASS * G * np.tan(lean - lean0)
    A = np.vstack([v, v ** 2]).T
    (a, b), *_ = np.linalg.lstsq(A, d, rcond=None)
    fit = A @ (a, b)
    out = dict(a=float(a), b=float(b), v=v.tolist(), d=d.tolist(), d_fit=fit.tolist(),
               rms_n=float(np.sqrt(np.mean((d - fit) ** 2))),
               ch20=dict(a=F.RD.MU_ROTOR * F.RD.MASS, b=0.5 * 1.20 * F.RD.CDA_XY))
    # validation: Lab 31.3's paired runs with the twin's drag
    import montecarlo_lab as MC
    mc = json.loads((RES / "montecarlo.json").read_text())
    ok = [r for r in mc["sitl"] if r["landed"] and r["t_hit"] and r["t_fs"]]
    saved = MC.RD.MU_ROTOR, MC.RD.CDA_XY, MC.RHO
    try:
        MC.RD.MU_ROTOR = a / F.RD.MASS             # the cheap model's two drag terms
        MC.RD.CDA_XY, MC.RHO = 2 * b / 1.20, 1.20
        pc = np.array([MC.paired_cheap(r, mc["t_fs"], mc["t_desc"]) for r in ok])
    finally:
        MC.RD.MU_ROTOR, MC.RD.CDA_XY, MC.RHO = saved
    ps = np.array([[r["n"], r["e"]] for r in ok])
    M = np.zeros((2 * len(ok), 3))
    M[0::2, 0], M[1::2, 0] = pc[:, 0], pc[:, 1]
    M[0::2, 1], M[1::2, 2] = 1.0, 1.0
    y = ps.reshape(-1)
    (k, bn, be), *_ = np.linalg.lstsq(M, y, rcond=None)
    res = y - M @ (k, bn, be)
    out["validation"] = dict(k=float(k), b_n=float(bn), b_e=float(be),
                             sigma=float(np.sqrt(np.mean(res ** 2))),
                             k_ch20=mc["paired"]["k"], sigma_ch20=mc["paired"]["sigma"])
    print(f"drag: a {a:.3f} N/(m/s), b {b:.4f} N/(m/s)^2, fit rms {out['rms_n']:.3f} N; "
          f"Ch 20 a {out['ch20']['a']:.3f}, b {out['ch20']['b']:.4f}")
    print(f"validation: k {k:.3f} (Ch 20's drag: {mc['paired']['k']:.3f}), scatter "
          f"{out['validation']['sigma']:.1f} m (was {mc['paired']['sigma']:.1f})")
    return out


# ------------------------------------------------------------------ part B: battery
def learn_curve():
    """Voltage at hover current against charge used, from Lab 31.1's new-pack flight."""
    z = np.load(RES / "model_series.npz")
    t, v, mah = z["sitl_t"], z["sitl_v"], z["sitl_mah"]
    air = t > 1.0                                  # skip take-off
    soc = 1 - mah[air] / 8400.0
    return soc, v[air]


def soc_from_v(curve, volt):
    soc, v = curve
    o = np.argsort(v)
    return np.interp(volt, v[o], soc[o])


def fly(name, capacity_ah, params=None, minutes=45):
    import sitl31 as S
    with S.SITL(name, F.frame_json(capacity_ah=capacity_ah), params=params,
                speedup=10) as s:
        s.ready()
        s.takeoff(10)
        t_arm = next((t for t, x in s.texts if "Arming motors" in x), s.s["t"])
        s.run_until(lambda st: st["mode"] in (S.MODE_ID["RTL"], S.MODE_ID["LAND"]),
                    minutes * 60)
        t_fs = s.s["t"]
        T = s.table()
        why = [x for t, x in s.texts if ("atter" in x or "ailsafe" in x) and t >= t_fs - 15]
        mode = S.MODES.get(int(s.s["mode"]))
        s.run_until(lambda st: not st["armed"], 150)
        mah_end = s.s["mah"]
    keep = slice(None, None, 20)
    used = float(T["mah"][-1])
    return dict(capacity_ah=capacity_ah, params=params or {}, minutes=(t_fs - t_arm) / 60,
                mode=mode, why=why[:4], mah_at_failsafe=used,
                true_left=1 - used / (capacity_ah * 1000), mah_landed=float(mah_end),
                true_left_landed=1 - mah_end / (capacity_ah * 1000),
                series=dict(t=(T["t"][keep] - t_arm) / 60, volt=T["volt"][keep],
                            amp=T["amp"][keep], mah=T["mah"][keep]))


def batlog(name):
    """ArduPilot's own battery log (BAT messages in the run's .BIN), every 5 s: the
    voltage, its sag-compensated 'resting' estimate and the resistance it estimated."""
    from pymavlink import mavutil
    import sitl31 as S
    f = sorted((S.RUN / name / "logs").glob("*.BIN"))[-1]
    m = mavutil.mavlink_connection(str(f))
    rows, last = [], -1e9
    while (x := m.recv_match(type="BAT", blocking=False)) is not None:
        t = x.TimeUS / 1e6
        if t - last >= 5.0:
            rows.append((t, x.Volt, x.VoltR, x.Curr, x.CurrTot, x.Res))
            last = t
    a = np.array(rows)
    t0 = a[np.argmax(a[:, 3] > 1.0), 0]               # first current: take-off
    return dict(t=(a[:, 0] - t0) / 60, volt=a[:, 1], volt_rest=a[:, 2], amp=a[:, 3],
                mah=a[:, 4], res=a[:, 5])


def estimate(curve, run):
    """Capacity of the pack from a window of the flight: C = used / (1 - SOC(V))."""
    s = run["series"]
    t = np.asarray(s["t"])
    w = (t >= WINDOW_MIN[0]) & (t <= WINDOW_MIN[1])
    soc = soc_from_v(curve, np.asarray(s["volt"])[w])
    c = np.asarray(s["mah"])[w] / (1 - soc)
    return dict(window_min=list(WINDOW_MIN), estimates_mah=c.tolist(),
                capacity_mah=float(np.median(c)), spread_mah=float(np.std(c)))


def battery_twin():
    curve = learn_curve()
    old = fly("twin_old", AGED_AH, minutes=40)
    est = estimate(curve, old)
    c = round(est["capacity_mah"], -1)
    new_p = dict(BATT_CAPACITY=c, BATT_LOW_MAH=round(0.2 * c), BATT_CRT_MAH=round(0.1 * c))
    new = fly("twin_new", AGED_AH, params=new_p, minutes=40)
    print(f"aged pack, old settings: {old['mode']} after {old['minutes']:.1f} min with "
          f"{100 * old['true_left']:.1f} % truly left: {old['why'][:2]}")
    print(f"twin's estimate {est['capacity_mah']:.0f} mAh (+- {est['spread_mah']:.0f}), "
          f"true {AGED_AH * 1000:.0f}")
    print(f"aged pack, twin's settings: {new['mode']} after {new['minutes']:.1f} min with "
          f"{100 * new['true_left']:.1f} % truly left")
    return dict(curve=dict(soc=curve[0][::20].tolist(), volt=curve[1][::20].tolist()),
                old=old, estimate=est, new_params=new_p, new=new)


def main():
    RES.mkdir(exist_ok=True)
    t0 = time.time()
    out = dict(drag=drag_twin())
    if "--no-sitl" not in sys.argv:
        out["battery"] = battery_twin()
    series = {}
    if "--no-sitl" not in sys.argv or "--batlog" in sys.argv:
        for k in ("old", "new"):
            for kk, vv in batlog(f"twin_{k}").items():
                series[f"{k}_bat_{kk}"] = vv
    if "battery" in out:
        for k in ("old", "new"):
            for kk, vv in out["battery"][k].pop("series").items():
                series[f"{k}_{kk}"] = np.asarray(vv)
    out["wall_s"] = round(time.time() - t0, 1)
    old = RES / "twin.json"
    if "battery" not in out and old.exists():
        prev = json.loads(old.read_text())
        if "battery" in prev:
            out["battery"] = prev["battery"]
    (RES / "twin.json").write_text(json.dumps(out, indent=1, default=float))
    if series:
        f = RES / "twin_series.npz"
        if f.exists():                             # keep what this run did not redo
            series = dict(np.load(f)) | series
        np.savez_compressed(f, **series)
    print("wall", out["wall_s"], "s")


if __name__ == "__main__":
    main()
