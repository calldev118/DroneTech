"""Section 23.1 and Lab 23.1 (part 1): RD-2's four nested loops, each given a step.

  rate      Acro, rate loop only: roll rate 0 -> 90 deg/s   (the innermost loop)
  angle     Stabilize: roll 0 -> 10 deg               (attitude around rate)
  velocity  Loiter-like: north speed 0 -> 2 m/s       (velocity around attitude)
  position  north 0 -> 5 m                            (position around velocity)
Each response is timed (10-90 % rise) so the bandwidth separation can be seen: every outer
loop should be several times slower than the loop inside it.

Run: python labs/ch23/cascade/cascade_lab.py      (about 40 s) -> results/cascade.npz/.json
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402

T0 = 0.5
RD2 = fcl.RD2_RATE          # RD-2's rate gains (Section 23.8)


def main():
    out, arrays = {}, {}
    hover_thr = 0.44
    # rate step (Acro, throttle held at hover)
    rate = math.radians(90)
    log, L, _ = fcl.run(1.2, lambda t: {"mode": "acro", "rates": (rate if t >= T0 else 0, 0, 0),
                                        "throttle": hover_thr, "rate_only": True},
                        fcl.params(**RD2))
    arrays.update(rate_t=log["t"], rate_p=log["w"][:, 0], rate_sp=L["rate_sp"][:, 0], rate_lt=L["t"])
    out["rate"] = fcl.step_info(log["t"], log["w"][:, 0], T0, rate)
    # angle step (Stabilize)
    ang = math.radians(10)
    log, L, _ = fcl.run(2.0, lambda t: {"mode": "stabilize", "roll": ang if t >= T0 else 0.0,
                                        "throttle": hover_thr}, fcl.params(**RD2))
    arrays.update(ang_t=log["t"], ang_roll=log["euler"][:, 0], ang_tgt=L["att_t"][:, 0],
                  ang_lt=L["t"], ang_rate_sp=L["rate_sp"][:, 0], ang_p=log["w"][:, 0])
    out["angle"] = fcl.step_info(log["t"], log["euler"][:, 0], T0, ang)
    # velocity step: a moving position target at 2 m/s with no shaping (a pure velocity step)
    p0 = np.array([0.0, 0.0, -10.0])

    def vel_sp(t):
        return {"mode": "pos", "pos": p0 + [max(0.0, t - T0) * 2.0, 0, 0]}
    prm = fcl.params(**RD2, SHAPING=False)
    log, L, _ = fcl.run(5.0, vel_sp, prm)
    arrays.update(vel_t=log["t"], vel_n=log["v"][:, 0])
    out["velocity"] = fcl.step_info(log["t"], log["v"][:, 0], T0, 2.0)
    # position step, without and with the command model
    for name, shaping in (("pos_raw", False), ("pos", True)):
        log, L, _ = fcl.run(8.0, lambda t: {"mode": "pos", "pos": p0 + [5.0 if t >= T0 else 0, 0, 0]},
                            fcl.params(**RD2, SHAPING=shaping))
        arrays[f"{name}_t"], arrays[f"{name}_n"] = log["t"], log["p"][:, 0]
        arrays[f"{name}_pitch"] = log["euler"][:, 1]
        out[name] = fcl.step_info(log["t"], log["p"][:, 0], T0, 5.0)
        out[name]["max_tilt_deg"] = float(np.degrees(np.abs(log["euler"][:, 1]).max()))
    for k, v in out.items():
        bw = 2.2 / v["rise"] if v["rise"] > 0 else float("nan")   # first-order equivalent
        v["bandwidth_rad_s"] = bw
        print(f"{k:9s} rise {v['rise']:.3f} s  overshoot {v['overshoot']:5.1f} %  settle "
              f"{v['settle']:.2f} s  ~bandwidth {bw:.2f} rad/s" +
              (f"  max tilt {v['max_tilt_deg']:.1f} deg" if "max_tilt_deg" in v else ""))
    fcl.save("cascade", out, **arrays)


if __name__ == "__main__":
    main()
