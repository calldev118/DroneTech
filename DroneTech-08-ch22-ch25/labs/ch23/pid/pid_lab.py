"""Section 23.2: a PID done right, three tests on RD-2 in the simulator.

  terms    P, PI and PID in RD-2's roll-rate loop, flying Stabilize: at 0.5 s a payload slides
           15 mm to the right (a steady 0.28 N m roll moment); at 3 s the pilot asks 10 deg of roll
  kick     a 90 deg/s rate-target step with no shaping: D on the raw error, D on the error with
           ArduPilot's 20 Hz target filter (FLTT), and D on the measurement
  ff       a 20 deg Stabilize step with and without the command model and its rate
           feed-forward (ATC_RATE_FF_ENAB 1 / 0)
  windup   a landing leg caught on a branch holds RD-2 at 40 deg of roll for 4 s, much harder
           than the motors can push, then breaks free: ArduPilot's anti-windup (integrator
           frozen while the mixer is saturated, plus IMAX 0.5) against each half alone and
           against neither (the handcart)
Run: python labs/ch23/pid/pid_lab.py   (about 1 minute) -> results/pid.json, pid.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402

RD2 = fcl.RD2_RATE


def main():
    out, arr = {}, {}
    T0, R = 0.3, math.radians(90)
    # ---- P, PI, PID: hold level (Stabilize) when a payload shifts, then a 10 deg roll step
    T_SHIFT, T_STEP, M_CG = 0.5, 3.0, 0.015 * fcl.RD.WEIGHT     # 0.279 N m
    terms = {"P": dict(ATC_RAT_RLL_I=0.0, ATC_RAT_RLL_D=0.0),
             "PI": dict(ATC_RAT_RLL_D=0.0), "PID": dict()}
    for name, extra in terms.items():
        deriv, undo = fcl.external_moment(lambda t, x: (M_CG if t >= T_SHIFT else 0.0, 0.0, 0.0))
        try:
            def sp(t):
                deriv.t = t
                return {"mode": "stabilize", "roll": math.radians(10) if t >= T_STEP else 0.0,
                        "throttle": 0.44}
            log, L, _ = fcl.run(5.0, sp, fcl.params(**dict(RD2, **extra)))
        finally:
            undo()
        roll = np.degrees(log["euler"][:, 0])
        held = (log["t"] > 2.5) & (log["t"] < T_STEP)
        after = log["t"] > T_STEP
        out[f"terms_{name}"] = dict(lean_deg=float(roll[held].mean()),
                                    step_peak=float(roll[after].max()),
                                    step_end=float(roll[log["t"] > 4.7].mean()))
        arr[f"terms_{name}_t"], arr[f"terms_{name}_roll"] = log["t"][::2], roll[::2]
        print(f"terms {name:3s}: lean while holding level {out[f'terms_{name}']['lean_deg']:.2f} deg,"
              f" 10 deg step peaks at {out[f'terms_{name}']['step_peak']:.1f}, ends at "
              f"{out[f'terms_{name}']['step_end']:.1f} deg")
    # ---- derivative kick
    kick = {"d_error_raw": dict(ATC_RAT_RLL_FLTT=0.0), "d_error_fltt": dict(ATC_RAT_RLL_FLTT=20.0),
            "d_meas": dict(D_ON="measurement", ATC_RAT_RLL_FLTT=0.0)}
    for name, extra in kick.items():
        prm = fcl.params(**RD2, ATC_ACC_R_MAX=0.0, **extra)
        log, L, _ = fcl.run(0.8, lambda t: {"mode": "acro", "rates": (R if t >= T0 else 0, 0, 0),
                                            "throttle": 0.44, "rate_only": True}, prm)
        info = fcl.step_info(log["t"], log["w"][:, 0], T0, R)
        dpk = float(np.abs(L["D"][:, 0]).max())
        upk = float(np.abs(L["out"][:, 0]).max())
        out[f"kick_{name}"] = dict(**info, d_peak=dpk, out_peak=upk,
                                   act_peak=float(L["act"][:, 1].max()))
        arr[f"kick_{name}_t"], arr[f"kick_{name}_D"] = L["t"], L["D"][:, 0]
        arr[f"kick_{name}_P"], arr[f"kick_{name}_out"] = L["P"][:, 0], L["out"][:, 0]
        arr[f"kick_{name}_p"] = np.interp(L["t"], log["t"], log["w"][:, 0])
        print(f"kick {name:13s}: D peak {dpk:.3f}, output peak {upk:.3f}, motor peak "
              f"{out[f'kick_{name}']['act_peak']:.3f}, overshoot {info['overshoot']:.1f} %")
    # ---- feed-forward and the command model
    A = math.radians(20)
    for name, ff in (("ff_on", 1), ("ff_off", 0)):
        prm = fcl.params(**RD2, ATC_RATE_FF_ENAB=ff)
        log, L, _ = fcl.run(2.0, lambda t: {"mode": "stabilize", "roll": A if t >= T0 else 0.0,
                                            "throttle": 0.44}, prm)
        info = fcl.step_info(log["t"], log["euler"][:, 0], T0, A)
        out[name] = dict(**info, rate_peak_deg=float(np.degrees(log["w"][:, 0].max())),
                         out_peak=float(np.abs(L["out"][:, 0] + L["ff"][:, 0]).max()))
        arr[f"{name}_t"], arr[f"{name}_roll"] = log["t"], log["euler"][:, 0]
        arr[f"{name}_tgt_t"], arr[f"{name}_tgt"] = L["t"], L["att_t"][:, 0]
        print(f"{name}: rise {info['rise'] * 1000:.0f} ms, overshoot {info['overshoot']:.1f} %,"
              f" peak rate {out[name]['rate_peak_deg']:.0f} deg/s")
    # ---- integrator windup: a snag holds the left arm down (positive roll... -> right wing up)
    K_SNAG, C_SNAG, PHI_SNAG, T_ON, T_OFF = 40.0, 2.0, math.radians(-40), 1.0, 5.0
    cases = {"ardupilot": dict(), "flags_only": dict(ATC_RAT_RLL_IMAX=5.0),
             "imax_only": dict(ANTIWINDUP=False),
             "no_antiwindup": dict(ANTIWINDUP=False, ATC_RAT_RLL_IMAX=5.0),
             "imax_02": dict(ATC_RAT_RLL_IMAX=0.2)}
    for name, extra in cases.items():
        def snag(t, x):
            if not T_ON <= t < T_OFF:
                return (0.0, 0.0, 0.0)
            q = x[6:10]
            phi = math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
            return (-K_SNAG * (phi - PHI_SNAG) - C_SNAG * x[10], 0.0, 0.0)
        deriv, undo = fcl.external_moment(snag)
        try:
            def sp(t):
                deriv.t = t
                return {"mode": "stabilize", "roll": 0.0, "throttle": 0.44}
            log, L, _ = fcl.run(10.0, sp, fcl.params(**RD2, **extra),
                                x0=fcl.MD.state0([0, 0, -60.0]))
        finally:
            undo()
        roll = np.degrees(log["euler"][:, 0])
        after = log["t"] >= T_OFF
        rec = np.where(np.abs(roll) > 5.0)[0]
        t_rec = float(log["t"][rec[-1]] - T_OFF) if len(rec) else 0.0
        i_rel = float(np.interp(T_OFF, L["t"], L["I"][:, 0]))
        out[f"windup_{name}"] = dict(roll_during_min=float(roll[(log["t"] > T_ON) & ~after].min()),
                                     roll_after_max=float(roll[after].max()),
                                     i_peak=float(np.abs(L["I"][:, 0]).max()), recover_s=t_rec,
                                     i_release=i_rel,
                                     height_lost=float(log["p"][:, 2].max() + 60.0))
        arr[f"windup_{name}_t"], arr[f"windup_{name}_roll"] = log["t"][::4], roll[::4]
        arr[f"windup_{name}_I"], arr[f"windup_{name}_lt"] = L["I"][:, 0], L["t"]
        print(f"windup {name:13s}: roll while held {out[f'windup_{name}']['roll_during_min']:.1f}"
              f" deg, after release max {out[f'windup_{name}']['roll_after_max']:.1f} deg, I peak "
              f"{out[f'windup_{name}']['i_peak']:.2f}, back within 5 deg after {t_rec:.2f} s")
    fcl.save("pid", out, **arr)


if __name__ == "__main__":
    main()
