"""Where does the return current flow? Lab 19.2 (Chapter 19).

    python3 labs/ch19/returnpath/returnpath.py   -> labs/ch19/results/returnpath.json

Part 1, cross-section. A 0.3 mm trace runs 1.51 mm above a 40 mm wide, 35 um thick
ground plane. The plane is cut into 200 side-by-side filaments. Each filament has a
resistance and an inductance, and every pair of filaments (and each filament and
the trace) has a mutual inductance. All the filaments join at both ends, so they
share one voltage drop. Solving that circuit at each frequency shows the return
current change from "spread evenly" (DC, resistance wins) to "packed under the
trace" (high frequency, inductance wins).

Part 2, top view. Current enters a plane at one via and leaves at another. At DC
it spreads along the paths of least resistance (Laplace's equation on the sheet).
At high frequency it follows the trace above it; a slot in the plane forces a detour.
"""
import json
import math
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

RHO_CU, MU0 = 1.72e-8, 4e-7 * math.pi
OUT = Path(__file__).resolve().parents[1] / "results"


# ----------------------------------------------------- the textbook answer --
def hf_density(x, h):
    """Return current per metre of plane width under a trace at height h (1 A, HF limit)."""
    return 1 / (math.pi * h) / (1 + (np.asarray(x) / h) ** 2)


def fraction_within(k):
    """Share of the HF return current within +-k*h of the trace centre line."""
    return 2 / math.pi * math.atan(k)


# ----------------------------------------------- Part 1: filament circuit --
def filament_return(freqs, W=40e-3, t=35e-6, h=1.51e-3, w=0.3e-3, N=200):
    """Return-current share of each plane filament at each frequency.
    Partial inductances per metre in 2D: L_ij = -(mu0/2pi) ln(d_ij) (+ a constant that
    cancels because the currents add to zero); a filament's own d is the geometric
    mean distance of its rectangle, 0.2235 (width + thickness)."""
    dw = W / N
    x = (np.arange(N) + 0.5) * dw - W / 2
    d = np.abs(x[:, None] - x[None, :])
    np.fill_diagonal(d, 0.2235 * (dw + t))
    L = -MU0 / (2 * np.pi) * np.log(d)
    Lt = -MU0 / (2 * np.pi) * np.log(np.hypot(x, h))     # trace to each filament
    R = RHO_CU / (dw * t)
    shares = []
    for f in freqs:
        wj = 2j * np.pi * f
        # unknowns: i_1..i_N and the common drop U.  Z i + jw Lt * I_trace - U = 0, sum i = -1
        A = np.zeros((N + 1, N + 1), complex)
        A[:N, :N] = wj * L + R * np.eye(N)
        A[:N, N] = -1
        A[N, :N] = 1
        b = np.zeros(N + 1, complex)
        b[:N] = -wj * Lt * 1.0
        b[N] = -1.0
        i = np.linalg.solve(A, b)[:N]
        shares.append(np.abs(i))
    return x, np.array(shares)


def share_near(x, shares, half):
    m = np.abs(x) <= half
    return shares[:, m].sum(axis=1) / shares.sum(axis=1)


# ---------------------------------------------- Part 2: current in a plane --
def plane_dc(src=(10.0, 30.0), snk=(50.0, 10.0), size=(60.0, 40.0), step=0.5, slot=None):
    """DC current density in a plane (sheet) fed at `src` and drained at `snk`.
    slot = (x, y_low, y_high, width): a cut where the plane has no copper.
    Returns x, y, Jx, Jy (A/mm per amp) on node grid."""
    nx, ny = int(size[0] / step) + 1, int(size[1] / step) + 1
    x = np.arange(nx) * step
    y = np.arange(ny) * step
    X, Y = np.meshgrid(x, y, indexing="ij")
    copper = np.ones((nx, ny), bool)
    if slot:
        sx, y0, y1, sw = slot
        copper &= ~((np.abs(X - sx) <= sw / 2) & (Y >= y0) & (Y <= y1))
    idx = -np.ones((nx, ny), int)
    idx[copper] = np.arange(copper.sum())
    rows, cols, vals = [], [], []
    for di, dj in ((1, 0), (0, 1)):
        a = copper[: nx - di, : ny - dj] & copper[di:, dj:]
        ia, ib = idx[: nx - di, : ny - dj][a], idx[di:, dj:][a]
        rows += [ia, ib, ia, ib]
        cols += [ia, ib, ib, ia]
        vals += [np.ones_like(ia), np.ones_like(ia), -np.ones_like(ia), -np.ones_like(ia)]
    n = copper.sum()
    G = sp.csr_matrix((np.concatenate(vals).astype(float),
                       (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
    rhs = np.zeros(n)
    rhs[idx[int(round(src[0] / step)), int(round(src[1] / step))]] = 1.0
    rhs[idx[int(round(snk[0] / step)), int(round(snk[1] / step))]] = -1.0
    G = G.tolil()
    G[0, :] = 0
    G[0, 0] = 1          # fix one node's potential: the sheet floats otherwise
    rhs[0] = 0
    phi = np.full((nx, ny), np.nan)
    phi[copper] = spla.spsolve(G.tocsr(), rhs)
    gx, gy = np.gradient(np.nan_to_num(phi), step, step)
    jx, jy = -gx, -gy
    jx[~copper] = jy[~copper] = 0
    return x, y, jx / step, jy / step


def hf_band(x, y, path, h=1.5):
    """HF return current density map: concentrated under a path (polyline, mm)."""
    X, Y = np.meshgrid(x, y, indexing="ij")
    dmin = np.full(X.shape, np.inf)
    for (x1, y1), (x2, y2) in zip(path, path[1:]):
        vx, vy = x2 - x1, y2 - y1
        u = np.clip(((X - x1) * vx + (Y - y1) * vy) / (vx * vx + vy * vy), 0, 1)
        dmin = np.minimum(dmin, np.hypot(X - x1 - u * vx, Y - y1 - u * vy))
    return 1 / (1 + (dmin / h) ** 2)


def detour_inductance_nH(length_mm, spacing_mm=3.0, radius_mm=0.5):
    """Extra loop inductance of a slot detour, treated as a two-wire line:
    current goes down one side of the slot and back up the other."""
    return MU0 / math.pi * math.log(spacing_mm / radius_mm) * length_mm * 1e-3 * 1e9


# ------------------------------------------------------------------ main --
def main():
    freqs = np.logspace(1, 8, 57)
    x, shares = filament_return(freqs)
    h = 1.51e-3
    near = share_near(x, shares, 3 * h)
    f_half = float(np.interp(0.5 * (near[0] + near[-1]), near, freqs))
    r = {
        "freqs": freqs.tolist(),
        "share_within_3h": near.tolist(),
        "share_within_3h_dc": float(near[0]),
        "share_within_3h_hf": float(near[-1]),
        "share_within_3h_ideal": fraction_within(3),
        "share_within_1h_ideal": fraction_within(1),
        "f_half_Hz": f_half,
        "x_mm": (x * 1e3).tolist(),
        "profiles": {str(f): (s / s.sum() / ((x[1] - x[0]) * 1e3)).tolist()
                     for f, s in zip(freqs, shares) if f in (10.0, 1e3, 1e4, 1e5, 1e8)},
        "detour_nH_15mm": detour_inductance_nH(15.0),
        "crossing_nH_2mm": 0.776 * 2,      # 0.25 mm trace on 1.6 mm FR-4 (pcbcalc)
    }
    # frequencies that are in the list exactly (logspace hits 10^k)
    r["profiles"] = {k: v for k, v in r["profiles"].items()}
    OUT.mkdir(exist_ok=True)
    (OUT / "returnpath.json").write_text(json.dumps(r))
    print(f"within +-3h: DC {near[0]:.3f}  HF {near[-1]:.3f}  ideal {fraction_within(3):.3f}")
    print(f"half-way frequency {f_half:.0f} Hz; profiles at {list(r['profiles'])}")
    print(f"slot detour 15 mm: {r['detour_nH_15mm']:.1f} nH vs crossing {r['crossing_nH_2mm']:.1f} nH")


if __name__ == "__main__":
    main()
