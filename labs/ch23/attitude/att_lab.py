"""Section 23.3: quaternion attitude control on RD-2.

  upset    RD-2 starts rolled 70 deg with its nose 120 deg off the wanted heading (a gust and
           a bump); the target is level, nose north, height held. Three controllers: ArduPilot's (command model, thrust vector and heading
           handled separately), the same without the command model, and a textbook one (one
           quaternion error, the same P on all three axes, no shaping). Altitude lost, drift,
           and the time until the thrust points within 10 deg of up
  tc       a 20 deg Stabilize step with ATC_INPUT_TC 0.05, 0.10 (default) and 0.25 s
  sqrt     the sqrt controller's rate demand against the angle error, next to plain P
Run: python labs/ch23/attitude/att_lab.py   (about 40 s) -> results/att.json, att.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402
from rd2fc.shaping import sqrt_controller  # noqa: E402
from rotlib import euler_to_q, q_to_dcm  # noqa: E402

RD2 = fcl.RD2_RATE


def main():
    out, arr = {}, {}
    # ---- upset recovery
    q0 = euler_to_q(math.radians(70), 0.0, math.radians(120))
    x0 = fcl.MD.state0([0, 0, -30.0], q=q0)
    cases = {"ardupilot": dict(),
             "no_shaping": dict(ATC_RATE_FF_ENAB=0),
             "textbook": dict(ATC_RATE_FF_ENAB=0, THRUST_HEADING_SPLIT=False, USE_SQRT=False)}
    for name, extra in cases.items():
        prm = fcl.params(**RD2, **extra)
        log, L, fc = fcl.run(3.0, lambda t: {"mode": "att", "yaw": 0.0}, prm, x0=x0)
        tilt = np.degrees(np.arccos(np.clip([q_to_dcm(q)[2, 2] for q in log["q"]], -1, 1)))
        yaw = np.degrees(log["euler"][:, 2])
        t10 = float(log["t"][np.argmax(tilt < 10)])
        ty = float(log["t"][np.argmax(np.abs(yaw) < 10)])
        drop = float(log["p"][:, 2].max() + 30.0)
        drift = float(np.linalg.norm(log["p"][:, :2], axis=1).max())
        out[f"upset_{name}"] = dict(t_tilt10=t10, t_yaw10=ty, height_lost=drop, drift=drift)
        arr[f"upset_{name}_t"], arr[f"upset_{name}_tilt"] = log["t"][::4], tilt[::4]
        arr[f"upset_{name}_yaw"], arr[f"upset_{name}_z"] = yaw[::4], log["p"][::4, 2]
        print(f"upset {name}: tilt < 10 deg after {t10:.2f} s, yaw within 10 deg after {ty:.2f} s,"
              f" height lost {drop:.2f} m, drift {drift:.2f} m")
    # ---- input time constant
    A, T0 = math.radians(20), 0.3
    for tc in (0.05, 0.10, 0.25):
        prm = fcl.params(**RD2, ATC_INPUT_TC=tc)
        log, L, _ = fcl.run(1.8, lambda t: {"mode": "stabilize", "roll": A if t >= T0 else 0.0,
                                            "throttle": 0.44}, prm)
        info = fcl.step_info(log["t"], log["euler"][:, 0], T0, A)
        out[f"tc_{tc}"] = dict(**info, rate_peak=float(np.degrees(log["w"][:, 0].max())),
                               out_peak=float(np.abs(L["out"][:, 0] + L["ff"][:, 0]).max()))
        arr[f"tc_{tc}_t"], arr[f"tc_{tc}_roll"] = log["t"], log["euler"][:, 0]
        print(f"TC {tc}: rise {info['rise'] * 1000:.0f} ms, overshoot {info['overshoot']:.1f} %,"
              f" peak rate {out[f'tc_{tc}']['rate_peak']:.0f} deg/s, peak roll output "
              f"{out[f'tc_{tc}']['out_peak']:.2f}")
    # ---- the sqrt controller curve (ATC_ANG_RLL_P 4.5, ATC_ACC_R_MAX 1100 deg/s^2 -> half)
    e = np.radians(np.linspace(0, 90, 361))
    a = math.radians(1100 / 2)
    arr["sqrt_e"] = e
    arr["sqrt_rate"] = np.array([sqrt_controller(x, 4.5, a) for x in e])
    arr["lin_rate"] = 4.5 * e
    out["sqrt"] = dict(linear_limit_deg=math.degrees(a / 4.5 ** 2),
                       rate_at_30=math.degrees(sqrt_controller(math.radians(30), 4.5, a)),
                       rate_at_60=math.degrees(sqrt_controller(math.radians(60), 4.5, a)),
                       lin_at_60=math.degrees(4.5 * math.radians(60)))
    print("sqrt:", {k: round(v, 1) for k, v in out["sqrt"].items()})
    fcl.save("att", out, **arr)


if __name__ == "__main__":
    main()
