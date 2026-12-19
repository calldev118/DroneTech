"""Finite elements from scratch: a plate with a hole, pulled (Section 10.7).

What FreeCAD + CalculiX did for the motor mount, in about 100 lines, in 2-D:
  1 mesh      a quarter of the plate (two lines of symmetry) in 4-node quadrilaterals
  2 element   stiffness Ke = sum over 2 x 2 Gauss points of B^T D B |J| t   (plane stress)
  3 assemble  all Ke into one sparse K;  4 loads: the pull on the top edge as nodal forces
  5 supports  symmetry: u_x = 0 on the left edge, u_y = 0 on the bottom edge;  6 solve K u = f
  7 stress    sigma = D B u at each node; the peak sits at the edge of the hole
Checked against the textbook answer (Heywood's formula for a hole in a strip) on finer and
finer meshes: convergence, the habit that makes FEA trustworthy.

Run:  python labs/ch10/fea/fem2d.py
"""
import math
import time

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

E, NU, T = 6000.0, 0.35, 3.0          # PA-CF printed (MPa), Poisson's ratio, thickness (mm)
W, H, D = 40.0, 80.0, 10.0            # strip width, length, hole diameter (mm)
S0 = 10.0                             # applied stress on the ends, MPa
GP = 1 / math.sqrt(3)
CORNERS = [(-1, -1), (1, -1), (1, 1), (-1, 1)]


def mesh(nt, nr, grade=1.8):
    """Quarter plate: lines from the hole edge to the outer boundary, crowded near the hole.
    The outer boundary (right edge, then top edge) is shared out so its corner is always a node."""
    a = D / 2
    n1 = round(nt * (H / 2) / (H / 2 + W / 2))         # divisions up the right edge
    n2 = nt - n1                                         # ... and along the top edge
    xy = []
    for i in range(nt + 1):
        th = math.pi / 2 * i / nt
        c, s = math.cos(th), math.sin(th)
        if i <= n1:
            p1 = np.array([W / 2, H / 2 * i / n1])
        else:
            p1 = np.array([W / 2 * (1 - (i - n1) / n2), H / 2])
        p0 = np.array([a * c, a * s])
        for j in range(nr + 1):
            xy.append(p0 + (p1 - p0) * (j / nr) ** grade)
    xy = np.array(xy)
    nid = lambda i, j: i * (nr + 1) + j  # noqa: E731
    el = np.array([[nid(i, j), nid(i, j + 1), nid(i + 1, j + 1), nid(i + 1, j)]
                   for i in range(nt) for j in range(nr)])
    return xy, el


def dmat():
    return E / (1 - NU ** 2) * np.array([[1, NU, 0], [NU, 1, 0], [0, 0, (1 - NU) / 2]])


def bmat(xe, xi, eta):
    """Strain-displacement matrix B (3 x 8) and |J| at natural point (xi, eta)."""
    dn = 0.25 * np.array([[-(1 - eta), (1 - eta), (1 + eta), -(1 + eta)],
                          [-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)]])
    J = dn @ xe
    dxy = np.linalg.solve(J, dn)
    B = np.zeros((3, 8))
    B[0, 0::2] = B[2, 1::2] = dxy[0]
    B[1, 1::2] = B[2, 0::2] = dxy[1]
    return B, np.linalg.det(J)


def solve(nt, nr):
    xy, el = mesh(nt, nr)
    Dm = dmat()
    n = len(xy)
    rows, cols, vals = [], [], []
    for e in el:
        xe = xy[e]
        ke = np.zeros((8, 8))
        for xi in (-GP, GP):
            for eta in (-GP, GP):
                B, dJ = bmat(xe, xi, eta)
                ke += B.T @ Dm @ B * dJ * T
        dofs = np.ravel([[2 * k, 2 * k + 1] for k in e])
        rows.append(np.repeat(dofs, 8))
        cols.append(np.tile(dofs, 8))
        vals.append(ke.ravel())
    ij = (np.concatenate(rows), np.concatenate(cols))
    K = sp.csr_matrix((np.concatenate(vals), ij), shape=(2 * n, 2 * n))  # repeated entries add

    f = np.zeros(2 * n)
    outer = [i * (nr + 1) + nr for i in range(nt + 1)]
    top = [k for k in outer if abs(xy[k, 1] - H / 2) < 1e-9]
    top.sort(key=lambda k: xy[k, 0])
    for a, b in zip(top[:-1], top[1:]):                 # traction S0 on each top-edge segment
        L = abs(xy[b, 0] - xy[a, 0])
        f[2 * a + 1] += S0 * T * L / 2
        f[2 * b + 1] += S0 * T * L / 2
    fixed = [2 * k for k in range(n) if abs(xy[k, 0]) < 1e-9] + [2 * k + 1 for k in range(n) if abs(xy[k, 1]) < 1e-9]
    free = np.setdiff1d(np.arange(2 * n), fixed)
    u = np.zeros(2 * n)
    u[free] = spla.spsolve(K[free][:, free].tocsc(), f[free])

    sig = np.zeros((n, 3))                              # stress at each element corner, averaged per node
    cnt = np.zeros(n)
    for e in el:
        ue = u[np.ravel([[2 * k, 2 * k + 1] for k in e])]
        for k, (xi, eta) in zip(e, CORNERS):
            B, _ = bmat(xy[e], xi, eta)
            sig[k] += Dm @ B @ ue
            cnt[k] += 1
    sig /= cnt[:, None]
    return xy, el, u, sig


def theory():
    kt_net = 2 + (1 - D / W) ** 3                       # Heywood's formula, finite-width strip
    return kt_net * W / (W - D)                         # peak / applied (gross) stress


def main():
    print(f"strip {W:.0f} x {H:.0f} mm, hole {D:.0f} mm (d/W = {D / W:.2f}), {T:.0f} mm PA-CF, pulled at {S0:.0f} MPa")
    kt = theory()
    print(f"textbook: Kt = 3 for a hole in a wide plate; Heywood for d/W {D / W:.2f}: peak = {kt:.3f} x {S0:.0f}"
          f" = {kt * S0:.2f} MPa\n")
    print(f"  {'mesh':>9s} {'nodes':>6s} {'unknowns':>8s} {'peak MPa':>9s} {'Kt':>6s} {'error':>7s} {'time s':>7s}")
    for nt in (3, 6, 12, 24, 48):
        t0 = time.time()
        xy, el, u, sig = solve(nt, 2 * nt)
        peak = sig[0, 1]                                # node 0: hole edge on the x axis, sigma_yy
        print(f"  {nt:3d} x {2 * nt:3d} {len(xy):6d} {2 * len(xy):8d} {peak:9.2f} {peak / S0:6.3f}"
              f" {(peak / S0 - kt) / kt * 100:+6.1f} % {time.time() - t0:7.2f}")
    s_top = sig[[k for k in range(len(xy)) if abs(xy[k, 1] - H / 2) < 1e-9], 1]
    print(f"\n  far from the hole the stress is back to {s_top.mean():.2f} MPa (applied {S0:.0f}): the load"
          " flows around the hole")
    print(f"  top edge moves {u[1::2].max() * 1000:.2f} um; an unholed strip would move"
          f" {S0 * H / 2 / E * 1000:.2f} um")


if __name__ == "__main__":
    main()
