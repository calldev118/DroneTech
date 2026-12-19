"""Lab 23.3, part 2: are the gains AUTOTUNE found in SITL safe on RD-2?

Takes the roll gains from results/autotune_sitl.json and judges them three ways:
  1. margins (Chapter 21's tools) on the plant SITL simulates (no motor lag), on RD-2's
     model (86 ms motor lag) and on Lab 21.1's hidden "truth" (heavier, slower, 3 ms ESC)
  2. a roll-rate step and a 20 deg Stabilize step in this chapter's simulator (RD-2's model,
     motor lag included), against RD-2's hand-made set from Section 23.8
  3. the same with the gains halved: what a careful first flight would use
Run: python labs/ch23/sitl/check_gains.py   (with tools/venv) -> results/check_gains.json/.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ch21"))
import fcl  # noqa: E402
import ctl  # noqa: E402

UNIT = 3.572                     # N m per unit of roll output at hover (tune_lab.roll_unit)


def margins(p, i, d, j=ctl.J, tau=ctl.TAU_M, esc=ctl.ESC_DELAY, gyro_hz=20.0):
    g = dict(ctl.GAINS, kp=p * UNIT, ki=i * UNIT, kd=d * UNIT, gyro_hz=gyro_hz)
    L, *_ = ctl.rate_loop(g, j, tau)
    return ctl.margins(L, ctl.loop_delay(esc=esc))


def main():
    at = json.loads((fcl.RESULTS / "autotune_sitl.json").read_text())
    a = at["after"]
    sets = {
        "sitl_autotune": dict(ATC_RAT_RLL_P=a["ATC_RAT_RLL_P"], ATC_RAT_RLL_I=a["ATC_RAT_RLL_I"],
                              ATC_RAT_RLL_D=a["ATC_RAT_RLL_D"], ATC_ANG_RLL_P=a["ATC_ANG_RLL_P"],
                              ATC_ACC_R_MAX=a["ATC_ACC_R_MAX"], INS_GYRO_FILTER=20.0),
        "rd2_hand": dict(fcl.RD2_RATE),
    }
    sets["sitl_half"] = dict(sets["sitl_autotune"])
    for k in ("ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D"):
        sets["sitl_half"][k] *= 0.5
    out, arr = {}, {}
    for name, s in sets.items():
        p, i, d = s["ATC_RAT_RLL_P"], s["ATC_RAT_RLL_I"], s["ATC_RAT_RLL_D"]
        gy = s.get("INS_GYRO_FILTER", 20.0)
        res = {"P": p, "I": i, "D": d}
        for plant, kw in (("sitl", dict(tau=0.002)), ("rd2", dict()),
                          ("truth", dict(j=ctl.TRUTH["J"], tau=ctl.TRUTH["tau_m"],
                                         esc=ctl.TRUTH["esc_delay"]))):
            m = margins(p, i, d, gyro_hz=gy, **kw)
            res[f"pm_{plant}"], res[f"gm_{plant}"] = m["pm"], m["gm_db"]
            res[f"wc_{plant}"] = m["wc"]
        R, T0 = math.radians(90), 0.3
        log, L, _ = fcl.run(1.2, lambda t: {"mode": "acro", "rates": (R if t >= T0 else 0, 0, 0),
                                            "throttle": 0.44, "rate_only": True}, fcl.params(**s))
        res["rate_step"] = fcl.step_info(log["t"], log["w"][:, 0], T0, R)
        arr[f"{name}_rate_t"], arr[f"{name}_rate"] = log["t"][::2], log["w"][::2, 0]
        A = math.radians(20)
        log, L, _ = fcl.run(2.0, lambda t: {"mode": "stabilize", "roll": A if t >= T0 else 0.0,
                                            "throttle": 0.44}, fcl.params(**s))
        res["angle_step"] = fcl.step_info(log["t"], log["euler"][:, 0], T0, A)
        arr[f"{name}_ang_t"], arr[f"{name}_ang"] = log["t"][::2], log["euler"][::2, 0]
        out[name] = res
        print(f"{name:13s} P {p:.4f} I {i:.4f} D {d:.5f}: PM SITL plant {res['pm_sitl']:.1f}, "
              f"RD-2 {res['pm_rd2']:.1f}, truth {res['pm_truth']:.1f} deg; GM RD-2 "
              f"{res['gm_rd2']:.1f} dB; rate step overshoot {res['rate_step']['overshoot']:.1f} %,"
              f" angle step overshoot {res['angle_step']['overshoot']:.1f} %")
    fcl.save("check_gains", out, **arr)


if __name__ == "__main__":
    main()
