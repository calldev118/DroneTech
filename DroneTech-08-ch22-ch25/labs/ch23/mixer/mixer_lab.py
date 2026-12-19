"""Section 23.4: the mixer when the motors run out of room, and airmode.

  static   ArduPilot's mixer (rd2fc.motors, a port of output_armed_stabilizing) given a roll
           demand it cannot fully meet: (a) near zero throttle with ATC_THR_MIX 0.1 / 0.5 / 1.0,
           (b) at full throttle (a punch-out), (c) a big yaw demand at hover (yaw is cut first).
           Next to it PX4's allocator (Chapter 20's port) with MC_AIRMODE 0 / 1 / 2.
  dive     RD-2 at 60 m in Stabilize; the pilot drops the throttle to zero for 1.6 s to come
           down fast, and 1.0 s in a gust rolls it (0.15 N m for 0.3 s). Without airmode,
           ArduCopter reads zero throttle held for 0.4 s as "shut down": it spools the motors
           down over MOT_SPOOL_TIME (0.5 s) and stops controlling attitude. With airmode the
           controller keeps working with ATC_THR_MIX_MAN; raising MAN gives it more room.
Run: python labs/ch23/mixer/mixer_lab.py   (about 30 s) -> results/mixer.json, mixer.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402
from rd2fc.motors import Motors  # noqa: E402
from rd2fc import params as PR  # noqa: E402
from quadsim import alloc as A  # noqa: E402

RD2 = fcl.RD2_RATE


def ap_case(roll, yaw, thr, mix, hover=0.44):
    P = fcl.MD.Params()
    m = Motors(P.r, P.spin, 0.07, 0.15, 0.95, 16.8, 13.2, 200, True)
    m.set_voltage(P.v_ocv)
    avg_max = max(thr, thr * (1 - mix) + hover * mix)
    u = m.mix(roll, 0.0, yaw, thr, avg_max)
    t = m.thrust_out
    got_roll = float(np.sum(m.f_r * t) / 1.0) * m.lift_max   # back in demand units
    got_yaw = float(np.sum(m.f_y * t)) * m.lift_max
    return dict(roll_asked=roll, yaw_asked=yaw, thr_asked=thr, mix=mix,
                roll_got=got_roll, yaw_got=got_yaw, thr_got=float(m.throttle_out),
                thrust_shares=[float(x) for x in t], limits={k: bool(v) for k, v in m.limit.items()})


def main():
    out, arr = {}, {}
    # ---- (a) a roll demand of 0.3 near zero throttle
    out["low_throttle"] = [ap_case(0.3, 0.0, 0.02, mix) for mix in (0.1, 0.5, 1.0)]
    # ---- (b) punch-out: full throttle with a 0.3 roll demand
    out["punch"] = ap_case(0.3, 0.0, 1.0, 0.5)
    # ---- (c) yaw: a 1.0 yaw demand with a 0.3 roll demand at hover
    out["yaw"] = ap_case(0.3, 1.0, 0.44, 0.5)
    for c in out["low_throttle"] + [out["punch"], out["yaw"]]:
        print(f"asked roll {c['roll_asked']:.2f} yaw {c['yaw_asked']:.2f} thr {c['thr_asked']:.2f}"
              f" mix {c['mix']}: got roll {c['roll_got']:.3f} yaw {c['yaw_got']:.3f} thr "
              f"{c['thr_got']:.3f}  shares {np.round(c['thrust_shares'], 3)}")
    # ---- PX4's allocator, same situation in newtons: roll moment 3.0 N m asked at 2 N total
    r, s = fcl.RD.rotor_positions()
    B = A.effectiveness(r, s, fcl.RD.C_YAW)
    t_min, t_max = 0.0, PR.steady_thrust(np.array([1.0]), fcl.RD.V_OCV)[0]
    px4 = []
    for am in (0, 1, 2):
        al = A.Allocator(B, t_min, t_max, "px4", am)
        for name, cmd in (("low", [2.0, 1.0, 0.0, 0.0]), ("low_yaw", [2.0, 1.0, 0.0, 0.3])):
            t = al(cmd)
            got = B @ t
            px4.append(dict(airmode=am, case=name, asked=cmd, got=[float(g) for g in got]))
            print(f"PX4 MC_AIRMODE {am} {name:8s}: asked {cmd} got {np.round(got, 3)}")
    out["px4"] = px4
    # ---- the dive
    T_CUT, T_BACK = 1.0, 2.6

    def gust_moment(t, x):
        return (0.15 if T_CUT + 1.0 <= t < T_CUT + 1.3 else 0.0, 0.0, 0.0)
    cases = {"no_airmode": dict(), "airmode": dict(AIRMODE=True),
             "airmode_man05": dict(AIRMODE=True, ATC_THR_MIX_MAN=0.5)}
    for name, extra in cases.items():
        deriv, undo = fcl.external_moment(gust_moment)
        try:
            def sp(t):
                deriv.t = t
                thr = 0.0 if T_CUT <= t < T_BACK else 0.46
                return {"mode": "stabilize", "roll": 0.0, "throttle": thr}
            log, L, fc = fcl.run(4.0, sp, fcl.params(**RD2, **extra),
                                 x0=fcl.MD.state0([0, 0, -60.0]))
        finally:
            undo()
        roll = np.degrees(log["euler"][:, 0])
        out[f"dive_{name}"] = dict(roll_max=float(np.abs(roll).max()),
                                   roll_at_back=float(np.interp(T_BACK, log["t"], roll)),
                                   drop=float(log["p"][:, 2].max() + 60.0),
                                   vz_max=float(log["v"][:, 2].max()))
        arr[f"dive_{name}_t"], arr[f"dive_{name}_roll"] = log["t"][::4], roll[::4]
        arr[f"dive_{name}_act"] = log["u"][::4]
        arr[f"dive_{name}_z"] = log["p"][::4, 2]
        print(f"dive {name:14s}: max roll {out[f'dive_{name}']['roll_max']:.1f} deg, roll when "
              f"throttle returns {out[f'dive_{name}']['roll_at_back']:.1f} deg, height lost "
              f"{out[f'dive_{name}']['drop']:.1f} m, max sink {out[f'dive_{name}']['vz_max']:.1f} m/s")
    fcl.save("mixer", out, **arr)


if __name__ == "__main__":
    main()
