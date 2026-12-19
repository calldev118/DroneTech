"""Kalman filter basics and Lab 22.2, RD-2's height estimator (book Sections 22.1, 22.3, 22.10).

    python labs/ch22/kalman/kalman.py         # about 30 s; needs results/flightlog.npz

Part 1  fuse(): two measurements weighted by their variances (Worked example 22.1).
Part 2  a one-state filter, by hand and in a loop: the gain falls as 1/k for a constant,
        and settles where the Riccati equation balances for a random walk.
Part 3  Lab 22.2: height and vertical speed from the barometer (50 Hz) and the
        accelerometer (400 Hz): a three-state filter [h, v, accel bias] that ignores the
        barometer's slow drift ("naive"), a four-state one that models it ("drift"), and
        the same with RD-2's downward LiDAR ("lidar"); and the third-order complementary
        filter that has the naive filter's structure.
Saves results/kalman.npz and results/kalman.json.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "attitude"))
import est as E  # noqa: E402
import attitude as ATT  # noqa: E402


# --- Part 1 --------------------------------------------------------------------------
def fuse(z1, s1, z2, s2):
    """Minimum-variance combination of two independent measurements (sigmas s1, s2)."""
    w1 = s2 ** 2 / (s1 ** 2 + s2 ** 2)
    z = w1 * z1 + (1 - w1) * z2
    s = math.sqrt(1.0 / (1.0 / s1 ** 2 + 1.0 / s2 ** 2))
    return z, s, w1


# --- Part 2 --------------------------------------------------------------------------
def kf1(z, r, q, x0, p0):
    """Scalar filter for x[k] = x[k-1] + w (variance q), z = x + v (variance r)."""
    x, p, out = x0, p0, []
    for zk in z:
        p = p + q                        # predict: uncertainty grows
        k = p / (p + r)                  # gain: how much to trust the new measurement
        x = x + k * (zk - x)             # update with the innovation
        p = (1 - k) * p                  # uncertainty shrinks
        out.append((x, p, k))
    return np.array(out)


def steady_gain(q, r):
    """Steady state of the scalar filter: p- = p + q with p = (1 - k) p-, k = p-/(p- + r)."""
    pm = 0.5 * (q + math.sqrt(q * q + 4 * q * r))      # predicted variance
    return pm / (pm + r), pm


# --- Part 3: the height filter --------------------------------------------------------
class HeightKF:
    """x = [h (m, up), v (m/s, up), b (m/s^2, accelerometer error along the vertical)]
    and, if drift=True, a fourth state d (m): the barometer's slow error.

    Predict at 400 Hz with the vertical acceleration from the IMU (attitude from an
    estimator); update with the barometer (z = h + d) at 50 Hz and, if given, the
    downward LiDAR (z = h) at 20 Hz."""
    def __init__(self, dt, drift=False, sig_acc=E.ACC_VIB, sig_bias=2e-3, r_baro=E.BARO_NOISE,
                 r_rng=E.RNG_NOISE, h0=0.0):
        n = 4 if drift else 3
        self.dt, self.n = dt, n
        self.x = np.zeros(n)
        self.x[0] = h0
        self.P = np.diag([0.5 ** 2, 0.1 ** 2, 0.2 ** 2, E.BARO_DRIFT ** 2][:n])
        F = np.eye(n)
        F[0, 1], F[0, 2], F[1, 2] = dt, -0.5 * dt * dt, -dt
        Q = np.zeros((n, n))
        Q[0, 0] = 0.25 * sig_acc ** 2 * dt ** 3          # white acceleration noise moves v and h
        Q[0, 1] = Q[1, 0] = 0.5 * sig_acc ** 2 * dt ** 2
        Q[1, 1] = sig_acc ** 2 * dt
        Q[2, 2] = sig_bias ** 2 * dt
        if drift:                                        # Gauss-Markov drift, as in the log
            a = math.exp(-dt / E.BARO_DRIFT_TAU)
            F[3, 3] = a
            Q[3, 3] = E.BARO_DRIFT ** 2 * (1 - a * a)
        self.F, self.Q = F, Q
        self.Bu = np.r_[0.5 * dt * dt, dt, np.zeros(n - 2)]
        self.Hb = np.r_[1.0, 0.0, 0.0, 1.0][:n]          # baro sees h + d
        self.Hr = np.r_[1.0, np.zeros(n - 1)]            # LiDAR sees h
        self.Rb, self.Rr = r_baro ** 2, r_rng ** 2

    def predict(self, a_up):
        self.x = self.F @ self.x + self.Bu * a_up
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z, H, R):
        y = z - H @ self.x                                # innovation
        S = H @ self.P @ H + R                            # its predicted variance
        K = self.P @ H / S                                # gain
        self.x = self.x + K * y
        self.P = self.P - np.outer(K, H @ self.P)
        return y, S, K


class Comp3:
    """Third-order complementary filter for height (the structure of ArduPilot's old
    AP_InertialNav): gains 3/T, 3/T^2, 1/T^3 put all three poles at -1/T."""
    def __init__(self, dt, T=2.0, h0=0.0):
        self.dt, self.k1, self.k2, self.k3 = dt, 3 / T, 3 / T ** 2, 1 / T ** 3
        self.h, self.v, self.b, self.err = h0, 0.0, 0.0, 0.0

    def step(self, a_up, z=None):
        if z is not None:
            self.err = z - self.h
        self.b -= self.k3 * self.err * self.dt
        a = a_up - self.b + self.k2 * self.err
        self.h += (self.v + self.k1 * self.err) * self.dt
        self.v += a * self.dt


def vertical_accel(q, f):
    """Upward acceleration from the specific force f (body) and the attitude q."""
    return -(E.RL.q_to_dcm(q) @ f + E.G_NED)[2]


def height_lab(L, q_est, drift=False, lidar=False):
    dt = 1.0 / E.IMU_HZ
    kf, c3 = HeightKF(dt, drift=drift), Comp3(dt)
    baro = ATT.Stream(L["baro_t"], L["baro"])
    rng = ATT.Stream(L["rng_t"], L["rng"])
    keys = ("h_kf", "v_kf", "b_kf", "d_kf", "sd", "h_c3", "v_c3")
    o = {k: [] for k in keys}
    innov, gains = [], []
    for t, q, a in zip(L["t"], q_est, L["acc"]):
        a_up = vertical_accel(q, a)
        kf.predict(a_up)
        z = baro.new(t)
        if z is not None:
            y, S, K = kf.update(z, kf.Hb, kf.Rb)
            innov.append((t, y, S))
            gains.append(K)
        r = rng.new(t)
        if lidar and r is not None:                       # slant range -> height
            kf.update(r * E.RL.q_to_dcm(q)[2, 2], kf.Hr, kf.Rr)
        c3.step(a_up, z)
        o["h_kf"].append(kf.x[0]), o["v_kf"].append(kf.x[1]), o["b_kf"].append(kf.x[2])
        o["d_kf"].append(kf.x[3] if drift else 0.0)
        o["sd"].append(math.sqrt(kf.P[0, 0]))
        o["h_c3"].append(c3.h), o["v_c3"].append(c3.v)
    out = {k: np.array(v) for k, v in o.items()}
    out["innov"], out["gains"] = np.array(innov), np.array(gains)
    return out


def score(L, out, air):
    h_true, v_true = -L["p"][:, 2], -L["v"][:, 2]
    e = out["h_kf"] - h_true
    return dict(h_rms=E.rms(e[air]), v_rms=E.rms(out["v_kf"][air] - v_true[air]),
                sd_mean=float(np.mean(out["sd"][air])),
                frac_2sigma=float(np.mean(np.abs(e[air]) < 2 * out["sd"][air])),
                gain_end=out["gains"][-1].tolist(),
                nis_mean=float(np.mean(out["innov"][:, 1] ** 2 / out["innov"][:, 2])))


def main():
    t0 = time.time()
    res = {}
    # Part 1: baro (0.15 m) and LiDAR (0.06 m, TFmini-S class, Ch 18) both read the height
    z, s, w = fuse(10.30, 0.15, 10.12, 0.06)
    res["fuse"] = dict(z=z, sigma=s, w_baro=w)
    # Part 2: a constant height read by the baro, and a random walk
    rng = np.random.default_rng(1)
    zc = 10.0 + 0.15 * rng.standard_normal(50)
    c = kf1(zc, 0.15 ** 2, 0.0, zc[0], 1.0)
    res["const"] = dict(first5=c[:5].tolist(), k50=float(c[-1, 2]), sd50=float(math.sqrt(c[-1, 1])))
    q, r = (0.05 ** 2), (0.15 ** 2)
    kss, pm = steady_gain(q, r)
    walk = np.cumsum(0.05 * rng.standard_normal(200)) + 10.0
    zr = walk + 0.15 * rng.standard_normal(200)
    rw = kf1(zr, r, q, zr[0], 1.0)
    res["walk"] = dict(k_ss=kss, p_minus=pm, k_end=float(rw[-1, 2]),
                       rms_meas=E.rms(zr - walk), rms_kf=E.rms(rw[50:, 0] - walk[50:]))
    # Part 3: Lab 22.2 with the Madgwick attitude of Lab 22.1
    L = dict(np.load(E.RESULTS / "flightlog.npz"))
    q_est = ATT.run_filter(L, ATT.Madgwick(L["q"][0]))
    air = (L["t"] >= ATT.AIR[0]) & (L["t"] <= ATT.AIR[1])
    h_true, v_true = -L["p"][:, 2], -L["v"][:, 2]
    kb = np.searchsorted(L["t"], L["baro_t"])
    vb = np.gradient(L["baro"], L["baro_t"])                     # speed from baro alone
    b_true = -(np.array([E.RL.q_to_dcm(qq) @ ba for qq, ba in zip(L["q"], L["ba"])]))[:, 2]
    runs = {"naive": height_lab(L, q_est), "drift": height_lab(L, q_est, drift=True),
            "lidar": height_lab(L, q_est, drift=True, lidar=True)}
    res["height"] = {k: score(L, o, air) for k, o in runs.items()}
    res["height"]["baro_rms"] = E.rms(L["baro"] - h_true[kb])
    res["height"]["baro_drift_rms"] = E.rms(L["baro_drift"])
    res["height"]["v_baro_rms"] = E.rms(vb - v_true[kb])
    res["height"]["c3_h_rms"] = E.rms(runs["naive"]["h_c3"][air] - h_true[air])
    res["height"]["c3_v_rms"] = E.rms(runs["naive"]["v_c3"][air] - v_true[air])
    res["height"]["bias_true_end"] = float(b_true[-1])
    res["height"]["bias_end"] = {k: float(o["b_kf"][-1]) for k, o in runs.items()}
    res["height"]["lidar_samples"] = int(len(L["rng"]))
    arrays = {f"{k}_{a}": v for k, o in runs.items() for a, v in o.items()}
    np.savez_compressed(E.RESULTS / "kalman.npz", t=L["t"], h_true=h_true, v_true=v_true,
                        baro_t=L["baro_t"], baro=L["baro"], vb=vb, b_true=b_true,
                        drift_true=L["baro_drift"], rng_t=L["rng_t"], rng=L["rng"],
                        walk=walk, zr=zr, rw=rw, zc=zc, c=c, **arrays)
    (E.RESULTS / "kalman.json").write_text(json.dumps(res, indent=1))
    f = res["fuse"]
    print(f"fuse: {f['z']:.3f} m +- {f['sigma']:.4f} (weight on baro {f['w_baro']:.3f})")
    print("constant: first gains", [round(x[2], 4) for x in res["const"]["first5"]],
          f"k50 {res['const']['k50']:.4f}, sd50 {res['const']['sd50']:.4f}")
    w = res["walk"]
    print(f"random walk: k_ss {w['k_ss']:.4f} (end {w['k_end']:.4f}), meas rms {w['rms_meas']:.3f},"
          f" filter rms {w['rms_kf']:.3f}")
    for k, v in res["height"].items():
        print(f"  {k}: {v}")
    print(f"({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
