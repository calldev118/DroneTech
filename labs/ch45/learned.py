"""Lab 45.2: a learned attitude controller, and where it stops working.

A small neural network (4 inputs, two hidden layers of 32 tanh units, 1 output) is
trained to copy RD-2's roll controller of Chapter 21 (angle P, rate PID, the same
gains and limits) from flights on Chapter 21's one-axis rig model. This is
*behaviour cloning*, the simplest way to learn a controller from an expert. Then
the clone and the PID fly the same tests:

  1. a 20 deg step on the model it was trained on;
  2. the same step on the rig's "truth" (inertia +12 %, motors 20 % slower, Ch 20);
  3. a 60 deg step, three times larger than any step it was trained on;
  4. a gust: 1.5 N m for 0.15 s while holding level.

Training data: 400 flights of 2 s with random steps up to +-20 deg, random gusts up
to +-0.6 N m, and random nudges added to the expert's command so that the data also
covers states a little off the expert's path. Pure NumPy, about 20 s.

Run: tools/venv/bin/python labs/ch45/learned.py
Writes results/learned.json and results/learned_series.npz.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent / "ch21"))
sys.path.insert(0, str(HERE.parent / "ch20"))
import ctl  # noqa: E402  (Chapter 21's rig: J, damping, motor lag, gains)

DT = 1.0 / ctl.LOOP_HZ                     # 2.5 ms
G = ctl.GAINS
RNG = np.random.default_rng(45)
TRAIN_STEP_DEG = 20.0


# ---------------------------------------------------------------- the rig and the expert
class Rig:
    """Roll rig of Chapter 21: J p' = L - b p + gust, motors as a first-order lag."""

    def __init__(self, j=ctl.J, tau_m=ctl.TAU_M):
        self.j, self.tau = j, tau_m
        self.phi = self.p = self.L = 0.0

    def step(self, u, gust=0.0):
        self.L += (u - self.L) * DT / self.tau
        pdot = (self.L - ctl.B_ROT * self.p + gust) / self.j
        self.p += pdot * DT
        self.phi += self.p * DT


class Expert:
    """Chapter 21's cascade: angle P -> rate PID (D on the measured rate, filtered)."""

    def __init__(self):
        self.i = 0.0
        self.p_prev = 0.0
        self.d = 0.0
        self.a = DT / (DT + 1.0 / (2 * math.pi * G["d_hz"]))

    def features(self, target, phi, p):
        """What the controller sees: angle error, rate, filtered rate change, integral."""
        dp = (p - self.p_prev) / DT
        self.d += self.a * (dp - self.d)
        self.p_prev = p
        return np.array([target - phi, p, self.d, self.i])

    def act(self, f):
        e_ang, p, d, _ = f
        r_cmd = np.clip(G["k_ang"] * e_ang, -G["rate_max"], G["rate_max"])
        e = r_cmd - p
        self.i = float(np.clip(self.i + G["ki"] * e * DT, -G["i_max"], G["i_max"]))
        u = G["kp"] * e + self.i - G["kd"] * d
        return float(np.clip(u, -ctl.L_MAX, ctl.L_MAX))


# ---------------------------------------------------------------- the network
class MLP:
    def __init__(self, sizes=(4, 32, 32, 1)):
        self.W = [RNG.normal(0, 1 / math.sqrt(a), (a, b)) for a, b in zip(sizes, sizes[1:])]
        self.b = [np.zeros(b) for b in sizes[1:]]
        self.mu = np.zeros(sizes[0])
        self.sd = np.ones(sizes[0])

    def forward(self, x, keep=False):
        h = (x - self.mu) / self.sd
        hs = [h]
        for k, (w, b) in enumerate(zip(self.W, self.b)):
            h = h @ w + b
            if k < len(self.W) - 1:
                h = np.tanh(h)
            hs.append(h)
        return (h[:, 0], hs) if keep else h[:, 0]

    def train(self, X, y, iters=4000, batch=512, lr=2e-3):
        self.mu, self.sd = X.mean(0), X.std(0) + 1e-9
        params = self.W + self.b
        m = [np.zeros_like(q) for q in params]
        v = [np.zeros_like(q) for q in params]
        losses = []
        for it in range(1, iters + 1):
            idx = RNG.integers(0, len(X), batch)
            out, hs = self.forward(X[idx], keep=True)
            g = 2 * (out - y[idx])[:, None] / batch           # d loss / d output
            grads_w, grads_b = [], []
            for k in range(len(self.W) - 1, -1, -1):
                grads_w.insert(0, hs[k].T @ g)
                grads_b.insert(0, g.sum(0))
                if k:
                    g = (g @ self.W[k].T) * (1 - hs[k] ** 2)
            for q, gr, mm, vv in zip(params, grads_w + grads_b, m, v):
                mm *= 0.9
                mm += 0.1 * gr
                vv *= 0.999
                vv += 0.001 * gr * gr
                q -= lr * (mm / (1 - 0.9 ** it)) / (np.sqrt(vv / (1 - 0.999 ** it)) + 1e-8)
            if it % 200 == 0:
                losses.append(float(np.mean((self.forward(X[:4000]) - y[:4000]) ** 2)))
        return losses


# ---------------------------------------------------------------- flights
def collect(n=400, t_end=2.0):
    X, y = [], []
    for _ in range(n):
        rig, ex = Rig(), Expert()
        target = math.radians(RNG.uniform(-TRAIN_STEP_DEG, TRAIN_STEP_DEG))
        t_gust = RNG.uniform(0.3, 1.5)
        gust = RNG.uniform(-0.6, 0.6)
        for k in range(int(t_end / DT)):
            t = k * DT
            f = ex.features(target, rig.phi, rig.p)
            u = ex.act(f)
            X.append(f)
            y.append(u)
            nudge = RNG.normal(0, 0.15)                   # explore off the expert's path
            rig.step(float(np.clip(u + nudge, -ctl.L_MAX, ctl.L_MAX)),
                     gust if t_gust <= t < t_gust + 0.1 else 0.0)
    return np.array(X), np.array(y)


def fly(policy, target_deg, rig=None, t_end=2.5, gust=(0.0, 0.0, 0.0)):
    """policy None = the expert. Returns t, phi (deg), u and the expert's u on the
    same states (to see how far the clone is from the expert where it actually flies)."""
    rig = rig or Rig()
    ex = Expert()
    target = math.radians(target_deg)
    T, PHI, U, UE = [], [], [], []
    for k in range(int(t_end / DT)):
        t = k * DT
        f = ex.features(target, rig.phi, rig.p)
        ue = ex.act(f)                                     # also keeps the integrator
        if policy is None:
            u = ue
        else:
            u = float(np.clip(policy.forward(f[None, :])[0], -ctl.L_MAX, ctl.L_MAX))
        g = gust[2] if gust[0] <= t < gust[0] + gust[1] else 0.0
        rig.step(u, g)
        T.append(t)
        PHI.append(math.degrees(rig.phi))
        U.append(u)
        UE.append(ue)
    return np.array(T), np.array(PHI), np.array(U), np.array(UE)


def step_info(t, phi, target):
    if target == 0:
        return dict(peak_deg=round(float(np.max(np.abs(phi))), 2),
                    final_deg=round(float(phi[-1]), 3))
    over = (np.max(phi) - target) / target * 100
    band = 0.02 * abs(target)
    out = np.nonzero(np.abs(phi - target) > band)[0]
    settle = t[out[-1] + 1] if len(out) and out[-1] + 1 < len(t) else (0.0 if not len(out)
                                                                         else float("nan"))
    rise = t[np.argmax(phi >= 0.9 * target)] if np.any(phi >= 0.9 * target) else float("nan")
    return dict(overshoot_pct=round(float(over), 1), settle_s=round(float(settle), 3),
                rise_s=round(float(rise), 3), final_deg=round(float(phi[-1]), 2))


def main():
    X, y = collect()
    net = MLP()
    losses = net.train(X, y)
    rms_train = float(np.sqrt(np.mean((net.forward(X) - y) ** 2)))
    span = dict(angle_err_deg=round(math.degrees(float(np.max(np.abs(X[:, 0])))), 1),
                rate_dps=round(math.degrees(float(np.max(np.abs(X[:, 1])))), 1),
                u_nm=round(float(np.max(np.abs(y))), 3))
    cases = {
        "nominal 20": dict(target=20.0, rig=lambda: Rig()),
        "truth 20": dict(target=20.0, rig=lambda: Rig(ctl.TRUTH["J"], ctl.TRUTH["tau_m"])),
        "step 60": dict(target=60.0, rig=lambda: Rig()),
        "gust": dict(target=0.0, rig=lambda: Rig(), gust=(0.3, 0.15, 1.5)),
    }
    out, series = {}, {}
    for name, c in cases.items():
        row = {}
        for who, pol in (("pid", None), ("net", net)):
            t, phi, u, ue = fly(pol, c["target"], c["rig"](), gust=c.get("gust",
                                                                         (0, 0, 0)))
            info = step_info(t, phi, c["target"])
            info["u_peak"] = round(float(np.max(np.abs(u))), 3)
            if who == "net":
                info["rms_vs_expert"] = round(float(np.sqrt(np.mean((u - ue) ** 2))), 4)
            row[who] = info
            series[f"{name}|{who}"] = np.c_[t, phi, u]
        out[name] = row
        print(name, row)
    res = dict(samples=len(X), rms_train=round(rms_train, 4), span=span,
               loss_curve=losses, cases=out, weights=sum(w.size for w in net.W) +
               sum(b.size for b in net.b))
    print("samples", len(X), "weights", res["weights"], "rms_train", res["rms_train"],
          "span", span)
    RES.mkdir(exist_ok=True)
    (RES / "learned.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(RES / "learned_series.npz",
                        **{k.replace(" ", "_").replace("|", "__"): v
                           for k, v in series.items()})


if __name__ == "__main__":
    main()
