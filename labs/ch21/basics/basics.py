"""Sections 21.1-21.3: feedback, models and time response, on RD-2's roll axis.

  1. The geyser shower: a person adjusting a tap with a dead time (the feedback-plots figure). ASSUMED
     numbers for a home bathroom: 2 s of mixing lag, 4 s for water to travel the pipe.
  2. Why feedback forgives a bad model: open-loop vs P-loop rate when the rotor damping is
     30 % off (Worked example 21.1).
  3. The roll plant as a transfer function and as a state-space model
     (Worked examples 21.2 and 21.3):
     the same poles both ways.
  4. Second-order time response: overshoot, peak time, settling time against damping
     ratio (Worked example 21.4), and the angle-loop rule zeta = 0.5 sqrt(w_rate / k_ang)
     (Worked example 21.6).

Run: python labs/ch21/basics/basics.py   -> results/basics.json, results/basics.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import ctl  # noqa: E402


def shower(gain, t_end=60.0, dt=0.05, dead=4.0, lag=2.0, look_every=1.0, target=40.0):
    """Water temperature at the skin. The bather looks every second and turns the tap by
    gain x (target - felt temperature). Tap 0..1 mixes 20 C cold with 60 C hot."""
    n = int(t_end / dt)
    tap = 0.25                                   # starts too cold: 30 C
    pipe = [20 + 40 * tap] * int(dead / dt)      # water already in the pipe
    temp = 20 + 40 * tap
    t_hist, temp_hist, tap_hist = [], [], []
    for k in range(n):
        t = k * dt
        if k % int(look_every / dt) == 0:
            tap = float(np.clip(tap + gain * (target - temp) / 40.0, 0.0, 1.0))
        pipe.append(20 + 40 * tap)
        arriving = pipe.pop(0)
        temp += (arriving - temp) * dt / lag     # mixing in the shower head
        t_hist.append(t); temp_hist.append(temp); tap_hist.append(tap)
    return np.array(t_hist), np.array(temp_hist), np.array(tap_hist)


def sensitivity_example():
    """Steady roll rate for a 1 rad/s request, with the rotor damping b right or 30 % high."""
    b0, b1 = ctl.B_ROT, 1.3 * ctl.B_ROT
    p_req = 1.0
    # open loop: command the moment that gives 1 rad/s with the model's b (steady: L = b p)
    l_ol = b0 * p_req
    ol = (l_ol / b0, l_ol / b1)
    kp = ctl.GAINS["kp"]
    cl = (kp / (kp + b0), kp / (kp + b1))        # P loop: kp (p_req - p) = b p
    return dict(b=b0, b_wrong=b1, open_loop=ol, p_loop=cl,
                open_change_pct=(ol[1] / ol[0] - 1) * 100,
                p_change_pct=(cl[1] / cl[0] - 1) * 100,
                sensitivity=b0 / (kp + b0), loop_gain=kp / b0)


def state_space():
    """x = [phi, p, L_act], u = L_cmd: phi' = p; p' = (L_act - b p)/J; L_act' = (u - L_act)/tau."""
    J, a, tau = ctl.J, ctl.A_DAMP, ctl.TAU_M
    A = np.array([[0, 1, 0], [0, -a, 1 / J], [0, 0, -1 / tau]])
    B = np.array([[0], [0], [1 / tau]])
    C = np.array([[1, 0, 0]])
    num, den = signal.ss2tf(A, B, C, np.zeros((1, 1)))
    return dict(A=A.tolist(), B=B.ravel().tolist(), eig=sorted(np.linalg.eigvals(A).real),
                tf_num=np.trim_zeros(np.round(num[0], 10), "f").tolist(), tf_den=den.tolist(),
                poles_tf=sorted(np.roots(den).real))


def second_order(zeta, wn=1.0, t=None):
    t = np.linspace(0, 12, 6001) if t is None else t
    _, y = signal.step(signal.lti([wn * wn], [1, 2 * zeta * wn, wn * wn]), T=t)
    return t, y


def specs(zeta, wn):
    wd = wn * math.sqrt(1 - zeta ** 2) if zeta < 1 else float("nan")
    return dict(overshoot_pct=100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))
                if zeta < 1 else 0.0,
                peak_s=math.pi / wd if zeta < 1 else float("nan"),
                settle_s=4 / (zeta * wn), rise_s=1.8 / wn)


def angle_rule(w_rate=20.1, k_values=(4.5, 10.0, 20.0)):
    """Rate loop as a first-order lag w_rate/(s + w_rate); angle P loop k: a second-order
    system with wn = sqrt(k w_rate), zeta = 0.5 sqrt(w_rate / k)."""
    out = []
    for k in k_values:
        wn, z = math.sqrt(k * w_rate), 0.5 * math.sqrt(w_rate / k)
        out.append(dict(k=k, wn=wn, zeta=z, **specs(z, wn)))
    return out


def main():
    res = {}
    sh = {}
    for g in (0.1, 0.2, 0.4):
        t, temp, tap = shower(g)
        sh[f"g{g}"] = temp
        over = temp.max() - 40
        res[f"shower_g{g}"] = dict(peak_C=float(temp.max()), overshoot_C=float(over),
                                   final_C=float(temp[-200:].mean()),
                                   swing_C=float(temp[-400:].max() - temp[-400:].min()))
    res["sensitivity"] = sensitivity_example()
    res["state_space"] = state_space()
    zetas = (0.2, 0.4, 0.6, 0.8, 1.0, 1.5)
    step_fam = {f"z{z}": second_order(z)[1] for z in zetas}
    res["specs"] = {f"z{z}": specs(z, 1.0) for z in zetas if z < 1}
    res["angle_rule"] = angle_rule()
    res["overshoot_10pct_zeta"] = float(
        -math.log(0.10) / math.sqrt(math.pi ** 2 + math.log(0.10) ** 2))
    ctl.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(ctl.RESULTS / "basics.npz", t_shower=t, t_step=second_order(1)[0],
                        **sh, **step_fam)
    (ctl.RESULTS / "basics.json").write_text(json.dumps(res, indent=1, default=float))
    s = res["sensitivity"]
    print(f"shower: { {k: round(v['peak_C'], 1) for k, v in res.items() if 'shower' in k} }")
    print(f"open loop: rate {s['open_loop'][0]:.3f} -> {s['open_loop'][1]:.3f}"
          f" ({s['open_change_pct']:+.1f} %); P loop {s['p_loop'][0]:.4f} ->"
          f" {s['p_loop'][1]:.4f} ({s['p_change_pct']:+.2f} %), S = {s['sensitivity']:.4f},"
          f" loop gain {s['loop_gain']:.1f}")
    ss = res["state_space"]
    print("state space eigenvalues", np.round(ss["eig"], 3), " tf poles",
          np.round(ss["poles_tf"], 3), " tf num", ss["tf_num"], "den", np.round(ss["tf_den"], 4))
    for r in res["angle_rule"]:
        print(f"angle P {r['k']}: wn {r['wn']:.2f} zeta {r['zeta']:.2f}"
              f" overshoot {r['overshoot_pct']:.1f} %")
    print("zeta for 10 % overshoot", round(res["overshoot_10pct_zeta"], 3))


if __name__ == "__main__":
    main()
