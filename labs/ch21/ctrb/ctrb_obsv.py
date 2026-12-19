"""Section 21.8: controllability and observability, by the rank tests.

  1. The rig (3 states: angle, rate, motor moment; one input): controllable? observable from
     the gyro alone? from an angle measurement alone? (Worked example 21.16)
  2. RD-2 in hover (Chapter 20's 16-state linear model, 4 duties):
       controllable with four motors; with all four tied to one command (collective only);
       with one motor stuck at its hover duty.
       observable from:  gyro | gyro + accelerometer | + barometer | + GNSS position |
                         + compass, and which states stay hidden (the null space).
     The sensor models are linearised from Chapter 20's model the same way as A and B.
Run: python labs/ch21/ctrb/ctrb_obsv.py  -> results/ctrb_obsv.json
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ch20"))
import ctl                                    # noqa: E402
from quadsim import model as QM               # noqa: E402
from quadsim import linear as QL              # noqa: E402
from quadsim.model import _dcm                # noqa: E402

NAMES = ["x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "p", "q", "r",
         "w1", "w2", "w3", "w4"]
B_EARTH = np.array([0.40, 0.0, 0.10])          # NED magnetic field direction (south India-like:
#                                                weak downward dip), normalised units: ASSUMED


def ctrb(A, B):
    n = A.shape[0]
    blocks, M = [B], B
    for _ in range(n - 1):
        M = A @ M
        blocks.append(M)
    return np.hstack(blocks)


def obsv(A, C):
    n = A.shape[0]
    blocks, M = [C], C
    for _ in range(n - 1):
        M = M @ A
        blocks.append(M)
    return np.vstack(blocks)


def rank(M, rel=1e-9):
    """Numerical rank after scaling each column (states have very different units)."""
    s = np.linalg.norm(M, axis=0)
    s[s == 0] = 1.0
    sv = np.linalg.svd(M / s, compute_uv=False)
    return int((sv > rel * sv[0]).sum())


def hidden(A, C, rel=1e-9):
    """States (or combinations) the sensors cannot see: null space of the observability
    matrix, described by the state names with the largest weights."""
    O = obsv(A, C)
    s = np.linalg.norm(O, axis=0)
    s[s == 0] = 1.0
    _, sv, vt = np.linalg.svd(O / s)
    tol = rel * sv[0]
    null = vt[(np.r_[sv, np.zeros(vt.shape[0] - len(sv))] <= tol)]
    out = []
    for v in null:
        v = v / s
        v = v / np.abs(v).max()
        out.append(" + ".join(f"{c:.2g} {NAMES[i]}" for i, c in enumerate(v) if abs(c) > 0.05))
    return out


def sensors(P, x0, u0, eps=1e-6):
    """Linearised sensor rows C (each sensor's reading against the 16 reduced states)."""
    xr0 = QL.reduced_from_full(x0)

    def read(xr):
        x = QL.full_from_reduced(xr, P.n)
        R = _dcm(x[6:10])
        acc = QM.accel_body(P, x, u0)          # specific force, body frame
        mag = R.T @ B_EARTH                    # field seen in the body frame
        return dict(gyro=x[10:13], accel=acc, baro=np.array([-x[2]]), gnss_pos=x[0:3],
                    gnss_vel=x[3:6], compass=mag)
    base = read(xr0)
    C = {k: np.zeros((len(v), 16)) for k, v in base.items()}
    for j in range(16):
        e = np.zeros(16)
        e[j] = eps
        up, dn = read(xr0 + e), read(xr0 - e)
        for k in C:
            C[k][:, j] = (up[k] - dn[k]) / (2 * eps)
    return C


def main():
    res = {}
    # ---- 1. the rig
    J, a, tau = ctl.J, ctl.A_DAMP, ctl.TAU_M
    A = np.array([[0, 1, 0], [0, -a, 1 / J], [0, 0, -1 / tau]])
    B = np.array([[0], [0], [1 / tau]])
    rig = dict(ctrb_rank=rank(ctrb(A, B)),
               obsv_gyro=rank(obsv(A, np.array([[0, 1, 0]]))),
               obsv_angle=rank(obsv(A, np.array([[1, 0, 0]]))),
               ctrb_matrix=ctrb(A, B).tolist())
    res["rig"] = rig
    # ---- 2. RD-2 in hover
    P = QM.Params()
    x0, u0 = QL.trim_hover(P)
    A, B = QL.jacobians(P, x0, u0)
    res["hover"] = dict(ctrb_4=rank(ctrb(A, B)),
                        ctrb_collective=rank(ctrb(A, B @ np.ones((4, 1)))),
                        ctrb_stuck=rank(ctrb(A, B[:, :3])),
                        ctrb_pairs=rank(ctrb(A, B @ np.array([[1, 0], [1, 0], [0, 1], [0, 1]]))))
    C = sensors(P, x0, u0)
    sets = [("gyro", ["gyro"]), ("gyro+accel", ["gyro", "accel"]),
            ("gyro+accel+baro", ["gyro", "accel", "baro"]),
            ("+gnss_pos", ["gyro", "accel", "baro", "gnss_pos"]),
            ("+compass", ["gyro", "accel", "baro", "gnss_pos", "compass"]),
            ("gyro+accel+baro+compass (no GNSS)", ["gyro", "accel", "baro", "compass"])]
    obs = []
    for name, keys in sets:
        Cs = np.vstack([C[k] for k in keys])
        obs.append(dict(sensors=name, rank=rank(obsv(A, Cs)), hidden=hidden(A, Cs)))
    res["hover"]["observe"] = obs
    ctl.RESULTS.mkdir(exist_ok=True)
    (ctl.RESULTS / "ctrb_obsv.json").write_text(json.dumps(res, indent=1))
    print("rig: controllable rank", rig["ctrb_rank"], "of 3; observable from gyro",
          rig["obsv_gyro"], "from angle", rig["obsv_angle"])
    h = res["hover"]
    print(f"hover (16 states): ctrb 4 motors {h['ctrb_4']}, collective only"
          f" {h['ctrb_collective']}, one motor stuck {h['ctrb_stuck']}, diagonal pairs"
          f" tied {h['ctrb_pairs']}")
    for o in obs:
        print(f"  {o['sensors']:36s} rank {o['rank']:2d}  hidden: {o['hidden']}")


if __name__ == "__main__":
    main()
