"""Section 21.5: Bode plot, gain and phase margins and delay, for RD-2's rate loop.

  1. Bode data of the open rate loop L(jw) = C P F e^{-sT}: crossover, phase margin, gain
     margin, delay margin.
  2. Where the phase goes at crossover: plant, PID, gyro filter, delay (Worked example 21.10).
  3. Margins on Lab 21.1's hidden truth (ctl.TRUTH: heavier, slower motors, 3 ms ESC) and with the
     7.5 % stronger roll moment the rig showed (actuator gain, Lab 21.1).
  4. Extra delay: phase margin against added delay; the delay margin (international call).
  5. Phase margin against overshoot: Kp swept, closed rate loop stepped (rule zeta ~ PM/100).
  6. The angle loop around the closed rate loop.
Run: python labs/ch21/bode/margins.py   -> results/margins.json, results/margins.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "locus"))
import ctl  # noqa: E402
from root_locus import cascade_angle_plant  # noqa: E402


def phase_deg(tf, w, delay=0.0):
    return float(np.degrees(np.angle(ctl.freqresp(tf, [w], delay)[0])))


def closed_rate_step(g, t, delay):
    """Rate step response p/p_sp of the loop (D on measurement), delay as 3rd-order Pade."""
    from scipy import signal
    import control as ct
    s = ct.tf("s")
    P = ct.tf(*ctl.plant_rate())
    F = ct.tf(*ctl.butter2(g["gyro_hz"]))
    wd = 2 * math.pi * g["d_hz"]
    Cpi = g["kp"] + g["ki"] / s
    Cfb = Cpi + g["kd"] * s * wd / (s + wd)
    D = ct.tf(*ct.pade(delay, 3))
    T = ct.minreal(Cpi * D * P / (1 + Cfb * D * P * F), verbose=False)
    _, y = ct.step_response(T, t)
    return y


def main():
    g = ctl.GAINS
    delay = ctl.loop_delay()
    L, C, P, F = ctl.rate_loop()
    w = np.logspace(-1, 3, 2000)
    h = ctl.freqresp(L, w, delay)
    m = ctl.margins(L, delay)
    res = dict(delay_s=delay, nominal=m)
    wc = m["wc"]
    parts = {"plant": phase_deg(P, wc), "pid": phase_deg(C, wc), "gyro_filter": phase_deg(F, wc),
             "delay": -math.degrees(wc * delay)}
    parts["total"] = sum(parts.values())
    res["phase_parts_at_wc"] = parts
    res["gain_parts_at_wc_db"] = {k: float(20 * np.log10(abs(ctl.freqresp(tf, [wc])[0])))
                                  for k, tf in (("plant", P), ("pid", C), ("gyro_filter", F))}
    # sensitivity peak: |S| = |1/(1+L)|
    S = 1 / (1 + h)
    res["ms"] = float(np.abs(S).max())
    res["ms_w"] = float(w[np.argmax(np.abs(S))])
    # robustness: Lab 20.3's hidden truth, and the actuator gain seen on the rig
    Lt, *_ = ctl.rate_loop(j=ctl.TRUTH["J"], tau_m=ctl.TRUTH["tau_m"])
    res["truth"] = ctl.margins(Lt, ctl.loop_delay(esc=ctl.TRUTH["esc_delay"]))
    act = 1.0753
    La = (L[0] * act, L[1])
    res["actuator_1075"] = ctl.margins(La, delay)
    # extra delay
    extra = np.linspace(0, 0.07, 141)
    pm_extra = [ctl.margins(L, delay + e)["pm"] for e in extra]
    # Kp sweep: PM against overshoot of the closed rate loop
    t = np.linspace(0, 1.5, 3001)
    sweep = []
    for kp in (0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
        gg = dict(g, kp=kp, ki=kp, kd=g["kd"] * kp / g["kp"])
        Lk, *_ = ctl.rate_loop(gg)
        mk = ctl.margins(Lk, delay)
        y = closed_rate_step(gg, t, delay)
        si = ctl.step_info(t, y, final=1.0)
        sweep.append(dict(kp=kp, pm=mk["pm"], wc=mk["wc"], gm_db=mk["gm_db"],
                          overshoot=si["overshoot"]))
    res["kp_sweep"] = sweep
    # the angle loop around the closed rate loop
    num_a, den_a = cascade_angle_plant()
    La_ang = (g["k_ang"] * num_a, den_a)
    res["angle_loop"] = ctl.margins(La_ang, 0.0)
    ha = ctl.freqresp(La_ang, w)
    ctl.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(ctl.RESULTS / "margins.npz", w=w, mag_db=20 * np.log10(np.abs(h)),
                        phase=np.degrees(np.unwrap(np.angle(h))), S_db=20 * np.log10(np.abs(S)),
                        re=h.real, im=h.imag, extra=extra, pm_extra=np.array(pm_extra),
                        ang_mag_db=20 * np.log10(np.abs(ha)),
                        ang_phase=np.degrees(np.unwrap(np.angle(ha))))
    (ctl.RESULTS / "margins.json").write_text(json.dumps(res, indent=1))
    print(f"nominal: wc {m['wc']:.2f} rad/s, PM {m['pm']:.1f} deg, GM {m['gm_db']:.1f} dB at"
          f" {m['w180']:.1f} rad/s, delay margin {m['delay_margin'] * 1000:.1f} ms"
          f" (loop delay {delay * 1000:.2f} ms), Ms {res['ms']:.2f} at {res['ms_w']:.1f} rad/s")
    print("phase at wc:", {k: round(v, 1) for k, v in parts.items()})
    print("gain at wc (dB):", {k: round(v, 2) for k, v in res["gain_parts_at_wc_db"].items()})
    for k in ("truth", "actuator_1075", "angle_loop"):
        r = res[k]
        print(f"{k}: wc {r['wc']:.2f}, PM {r['pm']:.1f}, GM {r['gm_db']:.1f} dB")
    for r in sweep:
        print(f"  kp {r['kp']:.2f}: wc {r['wc']:.1f} PM {r['pm']:.1f} GM {r['gm_db']:.1f}"
              f" overshoot {r['overshoot']:.1f} %")
    k0 = np.argmax(np.array(pm_extra) <= 0)
    print(f"PM reaches 0 at extra delay {extra[k0] * 1000:.1f} ms")


if __name__ == "__main__":
    main()
