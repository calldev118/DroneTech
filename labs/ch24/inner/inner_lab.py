"""Lab 24.2, part 1 (Sections 24.4 and 24.5): five ways to turn an angular-acceleration
demand into motor commands, all inside the same geometric attitude and position loops
(rd2adv/direct.py), against three things a real RD-2 meets:

  cg       a payload shift: 0.28 N m of roll moment appears at 2 s (15 mm, as in Ch 23)
  inertia  a camera gimbal and battery moved out: true inertia 1.5 x what the controller
           believes, then a 1 m sideways step at 2 s
  prop     a chipped propeller on rotor 1: 30 % less thrust at the same rpm, from 2 s

  inner = pid (ArduPilot-style rate PID), ndi, indi (rpm telemetry), smc (tanh boundary
  layer), smc-sign (pure sign switching)

Run:  python labs/ch24/inner/inner_lab.py      (about 2 minutes)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import acl                                              # noqa: E402
from rd2adv import direct as D, plant as PL, traj as TR  # noqa: E402

INNERS = ["pid", "ndi", "indi", "smc", "smc-sign"]
T_END = 7.0


class Step3m(TR.Hover):
    def __call__(self, t):
        p, z, *_ = super().__call__(t)
        if t >= 2.0:
            p = p + np.array([0.0, 1.0, 0.0])
        return p, z, z, z, z


def make(inner, traj):
    kw = dict(inner="smc", smc_phi=0.0) if inner == "smc-sign" else dict(inner=inner)
    return D.DirectFC(traj, pos_wn=1.6, att_p=6.0, rate_k=15.0, **kw)


def run(case, inner):
    P = acl.MD.Params()
    traj = TR.Hover()
    undo = None
    events = []
    if case == "cg":
        deriv, undo = acl.fcl.external_moment(lambda t, x: np.array([0.28 if t >= 2.0 else 0.0, 0, 0]))
    elif case == "inertia":
        P = acl.MD.Params(inertia=acl.RD.INERTIA * 1.5)
        traj = Step3m()
    elif case == "prop":
        def chip(sim):
            kt = np.full(4, sim.P.k_t)
            kt[0] *= 0.7
            sim.P.k_t = kt
        events = [(2.0, chip)]
    c = make(inner, traj)

    def sp(t):
        if undo is not None:
            deriv.t = t
        return {}
    try:
        log, _ = acl.fly(c, T_END, sp, P=P, events=events)
    finally:
        if undo is not None:
            undo()
    t = log["t"]
    m = t >= 2.0
    eul = np.degrees(log["euler"])
    ref = np.array([traj(tt)[0] for tt in t])
    e = np.linalg.norm(log["p"] - ref, axis=1)
    du = np.diff(log["u"][m], axis=0) / np.diff(t[m])[:, None]
    late = t >= T_END - 1.0
    cl = c.ctl_log()
    mc = cl["t"] >= 2.0
    att_err = np.degrees(np.linalg.norm(cl["e_R"][mc][:, :2], axis=1))
    out = dict(roll_peak=float(np.abs(eul[m, 0]).max()), pitch_peak=float(np.abs(eul[m, 1]).max()),
               pos_peak=float(e[m].max()), pos_end=float(e[late].mean()),
               roll_end=float(eul[late, 0].mean()),
               duty_rate_rms=float(np.sqrt(np.mean(du ** 2))),
               att_err_peak=float(att_err.max()), att_err_rms=float(np.sqrt(np.mean(att_err ** 2))))
    if case == "inertia":
        y = log["p"][:, 1]
        out.update(acl.step_info(t, y, 2.0, 1.0))
    return out, log


def main():
    res, arrays = {}, {}
    for case in ("cg", "inertia", "prop"):
        for inner in INNERS:
            out, log = run(case, inner)
            res[f"{case}_{inner}"] = out
            print(f"{case:8s} {inner:8s} attitude error peak {out['att_err_peak']:5.2f} deg"
                  f" rms {out['att_err_rms']:4.2f}, roll peak {out['roll_peak']:5.1f} deg, position peak"
                  f" {out['pos_peak'] * 100:5.1f} cm, end {out['pos_end'] * 100:5.1f} cm,"
                  f" duty rate {out['duty_rate_rms']:6.2f} /s"
                  + (f", overshoot {out['overshoot']:4.1f} %" if case == "inertia" else ""))
            k = f"{case}_{inner}"
            arrays[k + "_t"], arrays[k + "_euler"] = log["t"][::2], log["euler"][::2]
            arrays[k + "_p"], arrays[k + "_u"] = log["p"][::2], log["u"][::2]
    acl.save("inner", res, **arrays)


if __name__ == "__main__":
    main()
