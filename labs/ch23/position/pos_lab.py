"""Section 23.7: velocity, position and altitude control on RD-2.

  mission  a 30 m square at 10 m (Auto, WP_SPD 5 m/s, WP_RADIUS 2 m), calm and in 5 m/s wind
           with Dryden gusts from the west (Chapter 20's wind model, the same seed as Lab 20.1):
           track error, tilt, duty, energy
  climb    AltHold: the pilot asks 2.5 m/s up for 3 s, then 0 (vertical velocity loop)
  learn    MOT_THST_HOVER left at ArduCopter's 0.35 while RD-2 really needs about 0.44: hover
           learning (MOT_HOVER_LEARN) finds it in about 10 s; then AltHold is entered (integrator
           empty) with 0.35 and with the learned value: the altitude dip each gives
Run: python labs/ch23/position/pos_lab.py   (about 2 minutes) -> results/pos.json, pos.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402

RD2 = fcl.RD2_RATE
WPS = [(30.0, 0.0, -10.0), (30.0, 30.0, -10.0), (0.0, 30.0, -10.0), (0.0, 0.0, -10.0)]


def track_error(p):
    """Distance (m) from each point to the nearest leg of the square."""
    pts = [(0.0, 0.0)] + [w[:2] for w in WPS]
    best = np.full(len(p), np.inf)
    for a, b in zip(pts[:-1], pts[1:]):
        a, b = np.array(a), np.array(b)
        ab = b - a
        s = np.clip(((p[:, :2] - a) @ ab) / (ab @ ab), 0, 1)
        d = np.linalg.norm(p[:, :2] - (a + s[:, None] * ab), axis=1)
        best = np.minimum(best, d)
    return best


def main():
    out, arr = {}, {}
    # ---- mission
    for name, wspd in (("calm", 0.0), ("wind5", 5.0)):
        wind = fcl.WD.Wind(wspd, from_deg=270.0, gusts=wspd > 0, t_end=46.0, seed=3)
        log, L, fc = fcl.run(45.0, lambda t: {"mode": "auto", "wps": WPS, "yaw": 0.0},
                             fcl.params(**RD2), x0=fcl.MD.state0([0, 0, -10.0]), wind=wind,
                             log_every=4, sim_every=4)
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (log["q"][:, 1] ** 2 + log["q"][:, 2] ** 2),
                                            -1, 1)))
        te = track_error(log["p"])
        home = np.linalg.norm(log["p"][:, :2], axis=1)
        legs_done = log["t"] > 8.0
        t_done = float(log["t"][legs_done][np.argmax(home[legs_done] < 0.5)])
        p_batt = log["v_bus"] * log["i_batt"]
        res = dict(max_tilt=float(tilt.max()), track_rms=float(np.sqrt(np.mean(te ** 2))),
                   track_max=float(te.max()), alt_err_max=float(np.abs(log["p"][:, 2] + 10).max()),
                   speed_max=float(np.linalg.norm(log["v"][:, :2], axis=1).max()),
                   max_duty=float(log["u"].max()), t_home=t_done,
                   energy_wh=float(np.trapezoid(p_batt, log["t"]) / 3600))
        out[f"mission_{name}"] = res
        arr[f"m_{name}_t"], arr[f"m_{name}_p"] = log["t"], log["p"]
        arr[f"m_{name}_tilt"], arr[f"m_{name}_te"] = tilt, te
        arr[f"m_{name}_pd"] = L["pos_d"]
        print(f"mission {name}: track error rms {res['track_rms']:.2f} m, max {res['track_max']:.2f}"
              f" m; altitude error max {res['alt_err_max']:.2f} m; max tilt {res['max_tilt']:.1f}"
              f" deg; max speed {res['speed_max']:.2f} m/s; home after {t_done:.1f} s; max duty "
              f"{res['max_duty']:.3f}; {res['energy_wh']:.2f} Wh")
    # ---- climb
    log, L, fc = fcl.run(6.0, lambda t: {"mode": "althold",
                                         "climb": 2.5 if 1.0 <= t < 4.0 else 0.0},
                         fcl.params(**RD2), x0=fcl.MD.state0([0, 0, -10.0]))
    vz = -log["v"][:, 2]
    out["climb"] = dict(**fcl.step_info(log["t"], vz, 1.0, 2.5),
                        overshoot_stop_m=float(-log["p"][:, 2].max() - (-np.interp(4.0, log["t"],
                                                                                   log["p"][:, 2]))))
    arr["climb_t"], arr["climb_vz"] = log["t"], vz
    arr["climb_thr"], arr["climb_lt"] = L["thr"][:, 1], L["t"]
    print(f"climb: rise {out['climb']['rise']:.2f} s, overshoot {out['climb']['overshoot']:.1f} %")
    # ---- hover learning: learn for 30 s, then "enter AltHold" again with each hover value
    prm = fcl.params(**RD2, MOT_THST_HOVER=0.35, HOVER_LEARN=True)
    log, L, fc = fcl.run(30.0, lambda t: {"mode": "althold", "climb": 0.0}, prm,
                         x0=fcl.MD.state0([0, 0, -10.0]), log_every=8, sim_every=8)
    learned = float(L["hover"][-1])
    t63 = float(L["t"][np.argmax(L["hover"] >= 0.35 + 0.632 * (learned - 0.35))])
    arr["learn_t"], arr["learn_hover"] = L["t"], L["hover"]
    out["learn"] = dict(hover_end=learned, t63=t63)
    print(f"hover learning: 0.35 -> {learned:.3f} (63 % after {t63:.1f} s)")
    for name, hov in (("enter_035", 0.35), ("enter_learned", learned)):
        log, L, fc = fcl.run(4.0, lambda t: {"mode": "althold", "climb": 0.0},
                             fcl.params(**RD2, MOT_THST_HOVER=hov), x0=fcl.MD.state0([0, 0, -10.0]))
        z = -log["p"][:, 2]
        out[name] = dict(hover=hov, dip=float(10.0 - z.min()), vz_max=float(log["v"][:, 2].max()))
        arr[f"{name}_t"], arr[f"{name}_z"] = log["t"][::4], z[::4]
        print(f"{name}: altitude dip {out[name]['dip'] * 100:.1f} cm")
    fcl.save("pos", out, **arr)


if __name__ == "__main__":
    main()
