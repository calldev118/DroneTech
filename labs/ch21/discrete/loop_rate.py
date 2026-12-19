"""Section 21.6 and Lab 21.3: discrete-time control, and why flight controllers run fast.

  1. s -> z: RD-2's plant poles at 400 Hz (z = e^{sT}); the PI controller written three ways
     (backward Euler, Tustin, as code) (Worked example 21.12).
  2. Phase margin against loop rate, from the delay 1.5 T + ESC, for RD-2 and for a 5-inch
     racing quad (class numbers, ASSUMED below) (Worked example 21.13).
  3. Lab 21.3: the rig flown at 50 ... 1000 Hz with the gyro read once per loop ("direct",
     like an old flight controller) and at 200 Hz with 8 kHz sampling and filtering ("fast"):
     step overshoot, and the wobble that aliasing puts on the motors.
Run: python labs/ch21/discrete/loop_rate.py [quick]  -> results/loop_rate.json, .npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "rig"))
import ctl  # noqa: E402

# a 5-inch racing quad: class numbers, ASSUMED (650 g, 2306 motors on 6S, 220 mm diagonal)
RACER = dict(J=0.0015, tau_m=0.025, a=1.5, kp=0.10, ki=0.34, kd=0.0010, d_hz=70.0,
             gyro_hz=100.0, esc=0.0005)


def alias(f, fs):
    """Frequency a tone at f appears at after sampling at fs (folded into 0 .. fs/2)."""
    r = f % fs
    return min(r, fs - r)


def pm_vs_rate(rates):
    out = {"rd2": [], "racer": []}
    L, *_ = ctl.rate_loop()
    r = RACER
    Lr = ctl.tf_mul(ctl.pid(r["kp"], r["ki"], r["kd"], r["d_hz"]),
                    (np.array([1 / r["J"]]), np.polymul([1, r["a"]], [r["tau_m"], 1])),
                    ctl.butter2(r["gyro_hz"]))
    for fs in rates:
        m1 = ctl.margins(L, ctl.loop_delay(fs))
        m2 = ctl.margins(Lr, 1.5 / fs + r["esc"])
        out["rd2"].append(dict(fs=fs, pm=m1["pm"], wc=m1["wc"],
                               lost_deg=math.degrees(m1["wc"] * 1.5 / fs)))
        out["racer"].append(dict(fs=fs, pm=m2["pm"], wc=m2["wc"],
                                 lost_deg=math.degrees(m2["wc"] * 1.5 / fs)))
    return out


def discretise(T=1 / 400):
    g = ctl.GAINS
    poles_s = [0.0, -ctl.A_DAMP, -1 / ctl.TAU_M]
    poles_z = [math.exp(p * T) for p in poles_s]
    # PI: u = kp e + ki * integral(e)
    be = dict(b0=g["kp"] + g["ki"] * T, b1=-g["kp"])          # backward Euler
    tu = dict(b0=g["kp"] + g["ki"] * T / 2, b1=-g["kp"] + g["ki"] * T / 2)   # Tustin
    # both: u[k] = u[k-1] + b0 e[k] + b1 e[k-1]
    return dict(T=T, poles_s=poles_s, poles_z=poles_z, backward_euler=be, tustin=tu,
                fast_pole_from_euler_limit=2 / T)


def rig_runs(quick=False):
    import rig1dof as R
    runs = [(50, "direct"), (100, "direct"), (200, "direct"), (200, "fast"), (400, "direct"),
            (1000, "direct")]
    if quick:
        runs = [(200, "direct"), (200, "fast")]
    out, arrs = [], {}
    for fs, mode in runs:
        r = R.run(3.0, R.step_sp(10, 0.5, 2.0), ctrl=R.Cascade(loop_hz=fs, gyro_mode=mode))
        info = R.info(r, 0.5, 2.0, math.radians(10)) if len(r["t"]) and r["t"][-1] > 2.9 \
            else dict(overshoot=float("nan"), rise=float("nan"), settle=float("nan"))
        hold = (r["t"] > 1.4) & (r["t"] < 2.0)
        l = r["l_cmd"][hold]
        wob = l - np.convolve(l, np.ones(101) / 101, mode="same")
        wob = wob[60:-60]
        f = np.fft.rfftfreq(len(wob), 1 / 2000.0)
        spec = np.abs(np.fft.rfft(wob * np.hanning(len(wob))))
        k = int(np.argmax(spec[1:]) + 1)
        fell = bool(np.abs(r["phi"]).max() > math.radians(60))
        out.append(dict(fs=fs, mode=mode, overshoot=info["overshoot"], rise=info["rise"],
                        wobble_rms=float(np.sqrt(np.mean(wob ** 2))), wobble_hz=float(f[k]),
                        fell=fell, max_phi_deg=float(np.degrees(np.abs(r["phi"]).max()))))
        arrs[f"t_{fs}_{mode}"] = r["t"]
        arrs[f"phi_{fs}_{mode}"] = r["phi"]
        arrs[f"l_{fs}_{mode}"] = r["l_cmd"]
        print(out[-1], flush=True)
    return out, arrs


def main(quick=False):
    rates = [50, 100, 200, 250, 400, 500, 1000, 2000, 4000, 8000]
    res = dict(pm_vs_rate=pm_vs_rate(rates), discretise=discretise(), racer=RACER)
    f_bp = 2 * ctl.RD.RPM_HOVER / 60
    res["alias_blade"] = {str(fs): alias(f_bp, fs) for fs in (50, 100, 200, 250, 400, 1000)}
    for k in ("rd2", "racer"):
        print(k, [(d["fs"], round(d["pm"], 1), round(d["lost_deg"], 1))
                  for d in res["pm_vs_rate"][k]])
    print("discretise:", json.dumps(res["discretise"], default=lambda x: round(x, 5)))
    print("blade passage", round(f_bp, 1), "Hz appears at", res["alias_blade"])
    runs, arrs = rig_runs(quick)
    res["rig"] = runs
    ctl.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(ctl.RESULTS / "loop_rate.npz", **arrs)
    (ctl.RESULTS / "loop_rate.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main(quick=len(sys.argv) > 1 and sys.argv[1] == "quick")
