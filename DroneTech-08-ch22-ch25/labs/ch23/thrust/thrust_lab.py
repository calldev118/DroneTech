"""Section 23.5: thrust linearisation and battery-voltage compensation on RD-2.

  curve    RD-2's real thrust against ESC command at 16.8, 14.98 and 13.2 V (Chapter 20's
           motor model), and ArduPilot's model thrust = (1 - e) a + e a^2 with the default
           MOT_THST_EXPO 0.65 and with the fitted value
  gain     the loop gain each setting gives: newtons per unit of demand across the throttle
           range, relative to its value at hover (it should be flat)
  battery  the same demand at full and empty battery, with MOT_BAT_VOLT_MAX/MIN set
           (16.8/13.2 V) and left at 0 (ArduPilot's default: no compensation)
  flight   Stabilize roll steps at 13.2 V with and without compensation, and with the wrong
           expo, against the full-battery response
Run: python labs/ch23/thrust/thrust_lab.py   (about 40 s) -> results/thrust.json, thrust.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fcl  # noqa: E402
from rd2fc import params as PR  # noqa: E402
from rd2fc.motors import Motors  # noqa: E402

RD2 = fcl.RD2_RATE
VOLTS = (PR.V_FULL, fcl.RD.V_OCV, PR.V_EMPTY)


def thrust_of(m, a, v):
    """Real thrust (N, one motor) when ArduPilot asks for thrust share a at battery voltage v:
    the mixer multiplies demands by the compensation gain 1/lift_max, then thrust_to_actuator
    inverts the curve and divides by the voltage ratio."""
    m.set_voltage(v)
    return PR.steady_thrust(m.actuator(np.minimum(np.atleast_1d(a) * m.gain, 1.0)), v)


def main():
    out, arr = {}, {}
    # ---- the real curve
    a = np.linspace(0, 1, 101)
    u = 0.15 + 0.80 * a
    t_ref = PR.steady_thrust(np.array([0.95]), PR.V_FULL)[0]
    for v in VOLTS:
        arr[f"real_{v:.2f}"] = PR.steady_thrust(u, v) / t_ref
    arr["a"] = a
    e_fit = {f"{v:.2f}": PR.fit_expo(v=v)[0] for v in VOLTS}
    out["expo_fit"] = e_fit
    out["t_ref"] = float(t_ref)
    for e in (0.65, 0.07):
        arr[f"model_{e}"] = (1 - e) * a + e * a * a
    # ---- linearisation: thrust produced per unit demand, at the full battery
    P = fcl.MD.Params()
    dem = np.linspace(0.05, 0.95, 91)
    arr["dem"] = dem
    for e in (0.65, 0.07):
        m = Motors(P.r, P.spin, e, 0.15, 0.95, 16.8, 13.2, 200, True)
        T = thrust_of(m, dem, PR.V_FULL)
        g = np.gradient(T, dem)
        h = np.interp(0.42, dem, g)
        arr[f"gain_{e}"] = g / h
        arr[f"thr_{e}"] = T / t_ref
        out[f"lin_{e}"] = dict(gain_at_0p2=float(np.interp(0.2, dem, g) / h),
                               gain_at_0p8=float(np.interp(0.8, dem, g) / h),
                               thrust_err_max=float(np.max(np.abs(T / t_ref - dem))),
                               n_per_unit_hover=float(h))
        print(f"MOT_THST_EXPO {e}: loop gain at 0.2 = {out[f'lin_{e}']['gain_at_0p2']:.2f}, "
              f"at 0.8 = {out[f'lin_{e}']['gain_at_0p8']:.2f} (x hover); worst thrust error "
              f"{out[f'lin_{e}']['thrust_err_max'] * 100:.1f} % of full; {h:.2f} N per unit at hover")
    # ---- battery: thrust given for the same demand
    for comp in (True, False):
        m = Motors(P.r, P.spin, 0.07, 0.15, 0.95, 16.8, 13.2, 200, comp)
        res = {}
        for v in VOLTS:
            T = thrust_of(m, dem, v)
            res[f"{v:.2f}"] = dict(at_hover=float(np.interp(0.42, dem, T)),
                                   gain=float(np.interp(0.42, dem, np.gradient(T, dem))),
                                   max_share=float(thrust_of(m, 1.0, v)[0] / t_ref))
            arr[f"bat_{comp}_{v:.2f}"] = T / t_ref
        out[f"battery_comp_{comp}"] = res
        f, e_ = res[f"{PR.V_FULL:.2f}"], res[f"{PR.V_EMPTY:.2f}"]
        print(f"compensation {comp}: thrust at demand 0.42: {f['at_hover']:.2f} N full, "
              f"{e_['at_hover']:.2f} N empty ({(e_['at_hover'] / f['at_hover'] - 1) * 100:+.1f} %);"
              f" loop gain {(e_['gain'] / f['gain'] - 1) * 100:+.1f} %")
    # ---- flight: 20 deg roll steps
    A, T0 = math.radians(20), 0.3
    cases = {"full": (PR.V_FULL, {}), "empty_comp": (PR.V_EMPTY, {}),
             "empty_nocomp": (PR.V_EMPTY, dict(MOT_BAT_VOLT_MAX=0.0, MOT_BAT_VOLT_MIN=0.0)),
             "full_expo065": (PR.V_FULL, dict(MOT_THST_EXPO=0.65))}
    for name, (v, extra) in cases.items():
        Pv = fcl.MD.Params(v_ocv=v)
        hover = float(np.interp(fcl.RD.T_HOVER / t_ref, dem, dem))
        prm = fcl.params(**RD2, **extra)
        log, L, fc = fcl.run(1.6, lambda t: {"mode": "stabilize", "roll": A if t >= T0 else 0.0,
                                             "throttle": 0.44}, prm, P=Pv, v_rest=v)
        info = fcl.step_info(log["t"], log["euler"][:, 0], T0, A)
        out[f"step_{name}"] = info
        arr[f"step_{name}_t"], arr[f"step_{name}_roll"] = log["t"][::2], log["euler"][::2, 0]
        print(f"step {name:13s}: rise {info['rise'] * 1000:.0f} ms, overshoot "
              f"{info['overshoot']:.1f} %")
    fcl.save("thrust", out, **arr)


if __name__ == "__main__":
    main()
