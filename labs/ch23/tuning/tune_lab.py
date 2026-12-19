"""Section 23.8: tuning RD-2's rate loops, by analysis and in the simulator.

  1. What ArduPilot's numbers mean on RD-2: one unit of roll output in newton-metres, so that
     ATC_RAT_RLL_P can be compared with Chapter 21's design (kp in N m per rad/s).
  2. Margins of the rate loop (Chapter 21's tools) for ArduCopter's default gains, for
     Chapter 21's design, and for the gains this chapter settles on.
  3. Simulated rate steps while P and D are swept: where the loop starts to ring.
  4. The classic log signatures, made on purpose in the simulator: P too high, D too high with
     vibration, angle P too high, I too low against a CG offset.
Run: python labs/ch23/tuning/tune_lab.py   (about 3 minutes) -> results/tune.json, tune.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ch21"))
import fcl  # noqa: E402
import ctl  # noqa: E402  (Chapter 21's plant and margin tools)
from rd2fc.motors import Motors  # noqa: E402
from rd2fc import params as PR  # noqa: E402

T0 = 0.3
RATE = math.radians(90)


def roll_unit(v_ocv=fcl.RD.V_OCV, comp=True, expo=0.07, thr=0.44):
    """N m of roll moment per unit of ArduPilot roll output at hover (small-signal)."""
    P = fcl.MD.Params(v_ocv=v_ocv)
    m = Motors(P.r, P.spin, expo, 0.15, 0.95, 16.8, 13.2, 200, comp)
    m.set_voltage(v_ocv)
    d = 0.02
    mom = []
    for sgn in (+1, -1):
        u = m.mix(sgn * d, 0, 0, thr, thr)
        t = np.array([PR.steady_thrust(np.array([ui]), v_ocv)[0] for ui in u])
        mom.append(float(np.sum(-P.r[:, 1] * t)))
    return (mom[0] - mom[1]) / (2 * d)


def gains_si(p, i, d, unit):
    return dict(ctl.GAINS, kp=p * unit, ki=i * unit, kd=d * unit)


def margins(g, j=ctl.J, tau=ctl.TAU_M):
    L, *_ = ctl.rate_loop(g, j, tau)
    return ctl.margins(L, ctl.loop_delay())


def rate_step(prm, t_end=1.0, vib=0.0, dt=fcl.DT):
    log, L, _ = fcl.run(t_end, lambda t: {"mode": "acro", "rates": (RATE if t >= T0 else 0, 0, 0),
                                          "throttle": 0.44, "rate_only": True}, prm, dt=dt, vib=vib)
    return log, L


def osc_freq(t, y, t0):
    """Dominant frequency (Hz) of y after t0, from zero crossings of its deviation."""
    m = t >= t0
    y = y[m] - np.mean(y[m])
    zc = np.where(np.diff(np.sign(y)) != 0)[0]
    if len(zc) < 4:
        return float("nan")
    return float((len(zc) - 1) / 2 / (t[m][zc[-1]] - t[m][zc[0]]))


def main():
    out, arr = {}, {}
    unit = roll_unit()
    unit_full = roll_unit(16.8)
    unit_empty = roll_unit(13.2)
    unit_nocomp_empty = roll_unit(13.2, comp=False)
    unit_nocomp_full = roll_unit(16.8, comp=False)
    out["roll_unit"] = dict(half=unit, full=unit_full, empty=unit_empty,
                            nocomp_full=unit_nocomp_full, nocomp_empty=unit_nocomp_empty)
    print(f"roll unit at hover: {unit:.3f} N m (full {unit_full:.3f}, empty {unit_empty:.3f};"
          f" without compensation full {unit_nocomp_full:.3f}, empty {unit_nocomp_empty:.3f})")
    # ---- gain sets
    ch21 = ctl.GAINS
    sets = {
        "ap_default": (0.135, 0.135, 0.0036),
        "ch21": (ch21["kp"] / unit, ch21["ki"] / unit, ch21["kd"] / unit),
    }
    for k, (p, i, d) in sets.items():
        m = margins(gains_si(p, i, d, unit))
        out[f"margins_{k}"] = dict(P=p, I=i, D=d, **m)
        print(f"{k:11s} P {p:.4f} I {i:.4f} D {d:.5f}: wc {m['wc']:.1f} rad/s, PM {m['pm']:.1f} "
              f"deg, GM {m['gm_db']:.1f} dB, delay margin {m['delay_margin'] * 1000:.1f} ms")
    # ---- P and D sweeps in the simulator (rate steps)
    sweep = []
    for kpm in (0.5, 0.75, 1.0, 1.5, 2.0, 2.5):
        p = 0.135 * kpm
        prm = fcl.params(ATC_RAT_RLL_P=p, ATC_RAT_RLL_I=p)
        log, L = rate_step(prm)
        info = fcl.step_info(log["t"], log["w"][:, 0], T0, RATE)
        m = margins(gains_si(p, p, 0.0036, unit))
        sweep.append(dict(P=p, **info, pm=m["pm"], wc=m["wc"]))
        arr[f"sweepP_{kpm}"] = log["w"][::2, 0]
        print(f"  P {p:.3f}: overshoot {info['overshoot']:.1f} %, rise {info['rise'] * 1000:.0f} ms,"
              f" PM {m['pm']:.1f} deg")
    arr["sweep_t"] = log["t"][::2]
    out["sweep_P"] = sweep
    sweepd = []
    for d in (0.0, 0.0018, 0.0036, 0.0054, 0.0072):
        prm = fcl.params(ATC_RAT_RLL_D=d)
        log, L = rate_step(prm)
        info = fcl.step_info(log["t"], log["w"][:, 0], T0, RATE)
        m = margins(gains_si(0.135, 0.135, d, unit))
        sweepd.append(dict(D=d, **info, pm=m["pm"], wc=m["wc"]))
        print(f"  D {d:.4f}: overshoot {info['overshoot']:.1f} %, PM {m['pm']:.1f} deg")
    out["sweep_D"] = sweepd
    # ---- RD-2's tuned set (Chapter 21's design, rounded) against the defaults
    rd2 = fcl.RD2_RATE
    m = margins(gains_si(rd2["ATC_RAT_RLL_P"], rd2["ATC_RAT_RLL_I"], rd2["ATC_RAT_RLL_D"], unit)
                | dict(gyro_hz=rd2["INS_GYRO_FILTER"]))
    out["margins_rd2"] = dict(P=rd2["ATC_RAT_RLL_P"], D=rd2["ATC_RAT_RLL_D"], **m)
    mp = margins(gains_si(rd2["ATC_RAT_PIT_P"], rd2["ATC_RAT_PIT_I"], rd2["ATC_RAT_PIT_D"], unit)
                 | dict(gyro_hz=rd2["INS_GYRO_FILTER"]), j=fcl.RD.IYY)
    out["margins_rd2_pitch"] = mp
    print(f"RD-2 set: roll wc {m['wc']:.1f} PM {m['pm']:.1f} GM {m['gm_db']:.1f}; pitch wc "
          f"{mp['wc']:.1f} PM {mp['pm']:.1f} GM {mp['gm_db']:.1f}")
    for name, prm in (("default", fcl.params()), ("rd2", fcl.params(**rd2))):
        log, L = rate_step(prm)
        info = fcl.step_info(log["t"], log["w"][:, 0], T0, RATE)
        out[f"step_{name}"] = info
        arr[f"step_{name}"] = log["w"][::2, 0]
        print(f"  rate step {name}: overshoot {info['overshoot']:.1f} %, rise {info['rise'] * 1000:.0f} ms")
    # ---- the classic signatures, made on purpose (Stabilize, 10 deg roll steps)
    def wiggle(t):
        r = math.radians(10) * (1 if 0.5 <= t < 1.5 else 0)
        return {"mode": "stabilize", "roll": r, "throttle": 0.44}
    sig = {
        "good": (fcl.params(**rd2), 1.0, "rpm"),
        "p_high": (fcl.params(**dict(rd2, ATC_RAT_RLL_P=0.70, ATC_RAT_RLL_I=0.70)), 0.0, None),
        "d_high": (fcl.params(**dict(rd2, ATC_RAT_RLL_D=0.012, INS_GYRO_FILTER=80.0)), 1.0, None),
        "ang_high": (fcl.params(**dict(rd2, ATC_ANG_RLL_P=15.0, ATC_INPUT_TC=0.03)), 0.0, None),
        "i_low": (fcl.params(**dict(rd2, ATC_RAT_RLL_I=0.005)), 0.0, 0.015),
        "i_ok": (fcl.params(**rd2), 0.0, 0.015),
    }
    for name, (prm, vib, cg) in sig.items():
        P = fcl.MD.Params()
        notch = cg if cg == "rpm" else None
        cg = cg if not isinstance(cg, str) else None
        if cg:                                   # CG 15 mm right of the centre: steady roll moment
            r = P.r.copy()
            r[:, 1] -= cg
            P = P.copy(r=r)
        dt = fcl.DT_FAST if vib else fcl.DT
        sp = wiggle if not name.startswith("i_") else (lambda t: {"mode": "stabilize", "roll": 0.0,
                                                                  "throttle": 0.44})
        log, L, _ = fcl.run(3.0, sp, prm, dt=dt, P=P, vib=vib, notch=notch)
        k = max(1, int(round(0.0025 / dt)))
        arr[f"sig_{name}_t"] = log["t"][::k]
        arr[f"sig_{name}_roll"] = log["euler"][::k, 0]
        arr[f"sig_{name}_p"] = log["w"][::k, 0]
        arr[f"sig_{name}_tgt"] = np.interp(log["t"][::k], L["t"], L["att_t"][:, 0])
        arr[f"sig_{name}_act"] = log["u"][::k]
        arr[f"sig_{name}_D"] = np.interp(log["t"][::k], L["t"], L["D"][:, 0])
        g_late = L["gyro"][L["t"] > 1.6, 0]
        f = osc_freq(L["t"], L["gyro"][:, 0], 1.6) if np.std(g_late) > 0.02 else float("nan")
        act_noise = float(np.std(np.diff(log["u"][log["t"] > 2.0, 0])) / dt)
        roll_err = float(np.degrees(np.sqrt(np.mean((log["euler"][log["t"] > 2.0, 0]) ** 2))))
        out[f"sig_{name}"] = dict(osc_hz=f, act_slew_std=act_noise, roll_rms_deg=roll_err,
                                  roll_max_deg=float(np.degrees(np.abs(log["euler"][:, 0]).max())))
        print(f"  {name}: oscillation {f:.1f} Hz, motor command slew std {act_noise:.1f} /s,"
              f" roll rms after 2 s {roll_err:.2f} deg, max {out[f'sig_{name}']['roll_max_deg']:.1f}")
    fcl.save("tune", out, **arr)
    return out


if __name__ == "__main__":
    main()
