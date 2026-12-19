"""Linearisation (EKF) against the unscented transform (UKF) (book Section 22.4).

    python labs/ch22/ukf/ukf_demo.py          # a few seconds

A direction finder on the ground hears RD-2's radio: range 100 m (sigma 1 m, from the
signal's travel time) and bearing 30 degrees (sigma 15 degrees, a crude antenna). Where is
RD-2 in north and east, and how uncertain?
  Monte Carlo   200,000 random samples pushed through the exact formula (the truth)
  linearised    first-order Taylor series, what an EKF does: mean = f(mean), P = J P J^T
  unscented     2n + 1 = 5 sigma points pushed through the exact formula (UKF)
Saves results/ukf.npz and results/ukf.json.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import est as E  # noqa: E402

MEAN = np.array([100.0, math.radians(30.0)])           # range m, bearing rad (from north)
SIG = np.array([1.0, math.radians(15.0)])


def f(x):
    """Range and bearing to north and east (works on arrays of points, last axis = 2)."""
    r, b = x[..., 0], x[..., 1]
    return np.stack([r * np.cos(b), r * np.sin(b)], axis=-1)


def jac(x):
    r, b = x
    return np.array([[math.cos(b), -r * math.sin(b)], [math.sin(b), r * math.cos(b)]])


def sigma_points(m, P, alpha=1.0, beta=2.0, kappa=None):
    """Van der Merwe's scaled sigma points; kappa = 3 - n is Julier's choice."""
    n = len(m)
    kappa = 3 - n if kappa is None else kappa
    lam = alpha ** 2 * (n + kappa) - n
    S = np.linalg.cholesky((n + lam) * P)
    X = np.vstack([m, m + S.T, m - S.T])
    wm = np.full(2 * n + 1, 0.5 / (n + lam))
    wc = wm.copy()
    wm[0] = lam / (n + lam)
    wc[0] = lam / (n + lam) + 1 - alpha ** 2 + beta
    return X, wm, wc


def unscented(m, P, fn):
    X, wm, wc = sigma_points(m, P)
    Y = fn(X)
    ym = wm @ Y
    d = Y - ym
    return ym, (wc[:, None] * d).T @ d, X, Y, wm, wc


def main():
    P = np.diag(SIG ** 2)
    rng = np.random.default_rng(4)
    samples = MEAN + SIG * rng.standard_normal((200000, 2))
    Y = f(samples)
    mc_m, mc_P = Y.mean(0), np.cov(Y.T)
    lin_m = f(MEAN)
    J = jac(MEAN)
    lin_P = J @ P @ J.T
    ut_m, ut_P, X, Ys, wm, wc = unscented(MEAN, P, f)
    res = {}
    for name, m, C in (("monte_carlo", mc_m, mc_P), ("linearised", lin_m, lin_P),
                       ("unscented", ut_m, ut_P)):
        res[name] = dict(mean=m.tolist(), sd=np.sqrt(np.diag(C)).tolist(),
                         dist_from_center=float(np.linalg.norm(m)))
    res["exact_mean_range"] = MEAN[0] * math.exp(-SIG[1] ** 2 / 2)   # E[r cos(b - b0)] along the bearing
    res["sigma_points"] = X.tolist()
    res["weights_mean"] = wm.tolist()
    res["weights_cov"] = wc.tolist()
    np.savez_compressed(E.RESULTS / "ukf.npz", Y=Y[:20000], mc_m=mc_m, mc_P=mc_P, lin_m=lin_m,
                        lin_P=lin_P, ut_m=ut_m, ut_P=ut_P, X=X, Ys=Ys)
    (E.RESULTS / "ukf.json").write_text(json.dumps(res, indent=1))
    for k in ("monte_carlo", "linearised", "unscented"):
        r = res[k]
        print(f"{k:12s} mean N {r['mean'][0]:7.2f} E {r['mean'][1]:7.2f} m (range of mean "
              f"{r['dist_from_center']:6.2f}), sd N {r['sd'][0]:6.2f} E {r['sd'][1]:6.2f} m")
    print(f"exact: range of the mean {res['exact_mean_range']:.2f} m")
    print("sigma points (r, bearing deg):", [(round(x[0], 2), round(math.degrees(x[1]), 2)) for x in X])
    print("weights:", np.round(wm, 4), np.round(wc, 4))


if __name__ == "__main__":
    main()
