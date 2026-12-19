"""Lab 20.2: linearise RD-2 about hover and find where the straight-road picture fails
(book Section 20.6).

    python labs/ch20/linear/lin_lab.py

1. Trim (the duty that hovers) and the Jacobians A, B by central differences.
2. Eigenvalues -> the natural modes of a hovering quad, with names.
3. The 3-state hand model of the fore-aft motion (u, q, theta) and its roots.
4. The same roll pulse (left motors up, then down) given to the full and the linear model at
   three sizes: where does the linear model stop telling the truth?
Writes labs/ch20/results/linear.json and linear_pulses.npz.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import rd2model as RD  # noqa: E402
from quadsim import model as MD, linear as L  # noqa: E402
from rotlib import q_to_euler  # noqa: E402

PULSE = (0.20, 0.20)        # s: push, then pull back
T_END = 1.6


def name_mode(vec, lam):
    names = L.STATE_NAMES + [f"om{k + 1}" for k in range(len(vec) - 12)]
    mag = np.abs(vec)
    top = [names[k] for k in np.argsort(-mag)[:3] if mag[k] > 0.2 * mag.max()]
    return "+".join(top)


def roll_pulse(du):
    def u_fun(t, u0=None):
        d = np.zeros(4)
        if t < PULSE[0]:
            d = np.array([-du, du, du, -du])          # left motors (2, 3) up: roll right
        elif t < PULSE[0] + PULSE[1]:
            d = np.array([du, -du, -du, du])
        return d
    return u_fun


def main():
    P = MD.Params()
    x0, u0 = L.trim_hover(P)
    A, B = L.jacobians(P, x0, u0)
    lam, V = np.linalg.eig(A)
    order = np.argsort(lam.real)
    modes = []
    print(f"Trim: duty {u0[0]:.4f}, {x0[13] / RD.RPM2RAD:.0f} rpm\n\nEigenvalues of A (16 x 16):")
    for k in order:
        l = lam[k]
        if l.imag < -1e-9:
            continue
        what = name_mode(V[:, k], l)
        tau = -1 / l.real if abs(l.real) > 1e-9 else float("inf")
        per = 2 * np.pi / abs(l.imag) if abs(l.imag) > 1e-9 else None
        modes.append(dict(re=l.real, im=l.imag, states=what, tau=tau, period=per))
        extra = f"period {per:.2f} s" if per else ""
        dbl = f", doubles every {np.log(2) / l.real:.2f} s" if l.real > 1e-9 else ""
        print(f"  {l.real:+9.4f} {'+/-' if per else '   '} {abs(l.imag):7.4f}j   {what:22s} {extra}{dbl}")
    # ---- the 3-state hand model: u' = Xu u - g theta, q' = Mu u + Mq q, theta' = q
    Xu, Mu, Mq = A[3, 3], A[10, 3], A[10, 10]
    poly = [1.0, -(Xu + Mq), Xu * Mq, RD.G * Mu]
    roots = np.roots(poly)
    print(f"\nHand model (pitch/fore-aft): Xu {Xu:.4f} 1/s, Mu {Mu:.4f} rad/(m s), Mq {Mq:.4f} 1/s")
    print(f"  s^3 + {poly[1]:.4f} s^2 + {poly[2]:.4f} s + {poly[3]:.4f} = 0 -> roots "
          + ", ".join(f"{r.real:+.3f}{r.imag:+.3f}j" for r in roots))
    Mu0 = 0.0
    roots0 = np.roots([1.0, -(Xu + Mq), Xu * Mq, RD.G * Mu0])
    print("  with the rotor plane AT the CG (Mu = 0): " + ", ".join(f"{r.real:+.3f}{r.imag:+.3f}j" for r in roots0))
    # ---- pulses: full model vs linear model
    pulses = {}
    xr0 = L.reduced_from_full(x0)
    for du in (0.005, 0.02, 0.05):
        uf = roll_pulse(du)
        sim_x = x0.copy()
        dt = 0.002
        ts, full = [], []
        t = 0.0
        while t <= T_END + 1e-9:
            ts.append(t)
            full.append(np.concatenate([sim_x[0:6], q_to_euler(sim_x[6:10])]))
            sim_x = MD.rk4(P, sim_x, u0 + uf(t), np.zeros(3), dt)
            t += dt
        full = np.array(full)
        tl, lin = L.simulate_linear(A, B, xr0, u0, lambda tt: u0 + uf(tt), T_END, dt)
        k = min(len(ts), len(tl))
        pulses[f"{du:g}"] = dict(t=np.array(ts[:k]), roll=full[:k, 6], y=full[:k, 1], z=full[:k, 2],
                                 roll_lin=lin[:k, 6], y_lin=lin[:k, 1], z_lin=lin[:k, 2])
        pk = np.degrees(np.abs(full[:k, 6]).max())
        e_roll = np.degrees(np.abs(full[:k, 6] - lin[:k, 6]).max())
        e_y = np.abs(full[:k, 1] - lin[:k, 1]).max()
        e_z = np.abs(full[:k, 2] - lin[:k, 2]).max()
        print(f"\nPulse du = {du:.3f}: peak roll {pk:.1f} deg; largest linear error: roll {e_roll:.2f} deg,"
              f" y {e_y:.3f} m, height {e_z:.3f} m (linear predicts no height change)")
        pulses[f"{du:g}"].update(peak=pk, e_roll=e_roll, e_y=e_y, e_z=e_z)
    RD.RESULTS.mkdir(parents=True, exist_ok=True)
    np.savez(RD.RESULTS / "linear_pulses.npz",
             **{f"{k}_{n}": v for k, d in pulses.items() for n, v in d.items() if isinstance(v, np.ndarray)})
    out = dict(trim_duty=u0[0], trim_rpm=x0[13] / RD.RPM2RAD, modes=modes,
               hand=dict(Xu=Xu, Mu=Mu, Mq=Mq, roots=[[r.real, r.imag] for r in roots],
                         roots_mu0=[[r.real, r.imag] for r in roots0]),
               pulses={k: {n: v for n, v in d.items() if not isinstance(v, np.ndarray)} for k, d in pulses.items()},
               A=A.tolist(), B=B.tolist())
    (RD.RESULTS / "linear.json").write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
