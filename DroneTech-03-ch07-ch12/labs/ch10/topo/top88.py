"""Topology optimisation: let the computer decide where the material goes (Section 10.7).

A Python version of the famous "88-line" SIMP code (Andreassen, Clausen, Schevenels, Lazarov and
Sigmund, 2011). The design area is a grid of square elements, each with a density x between 0
(empty) and 1 (solid). Stiffness of an element = x^p E (p = 3 makes "half full" a bad deal, so
the answer is pushed to solid or empty). The loop:
    solve the FE model -> how much each element contributes to stiffness (the sensitivity)
    -> filter it (no chequerboards, no features smaller than rmin) -> move material from where
    it does little to where it does much (optimality criteria), keeping the volume at volfrac.
Problem: a bracket held at its left edge (the arm), pushed up at the middle of its right edge
(the motor), 40 % of the area may be material. Saves snapshots for the book's figure.

Run:  python labs/ch10/topo/top88.py          (about 20 s)
"""
import pathlib

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

HERE = pathlib.Path(__file__).resolve().parent


def top88(nelx=120, nely=48, volfrac=0.40, penal=3.0, rmin=2.0, iters=200, snaps=(1, 5, 15, 40)):
    E0, Emin, nu = 1.0, 1e-9, 0.3
    A11 = np.array([[12, 3, -6, -3], [3, 12, 3, 0], [-6, 3, 12, -3], [-3, 0, -3, 12]])
    A12 = np.array([[-6, -3, 0, 3], [-3, -6, -3, -6], [0, -3, -6, 3], [3, -6, 3, -6]])
    B11 = np.array([[-4, 3, -2, 9], [3, -4, -9, 4], [-2, -9, -4, -3], [9, 4, -3, -4]])
    B12 = np.array([[2, -3, 4, -9], [-3, 2, 9, -2], [4, 9, 2, 3], [-9, -2, 3, 2]])
    KE = 1 / (1 - nu ** 2) / 24 * (np.block([[A11, A12], [A12.T, A11]])
                                   + nu * np.block([[B11, B12], [B12.T, B11]]))
    nodenrs = np.arange((1 + nelx) * (1 + nely)).reshape(1 + nelx, 1 + nely).T
    edofvec = (2 * nodenrs[:-1, :-1] + 2).T.ravel()
    edofmat = edofvec[:, None] + np.array([0, 1, 2 * nely + 2, 2 * nely + 3, 2 * nely, 2 * nely + 1, -2, -1])
    iK = np.kron(edofmat, np.ones((8, 1), int)).ravel()
    jK = np.kron(edofmat, np.ones((1, 8), int)).ravel()
    ndof = 2 * (nelx + 1) * (nely + 1)

    # load: unit force UP at the middle of the right edge; support: whole left edge fixed
    F = np.zeros(ndof)
    F[2 * (nelx * (nely + 1) + nely // 2) + 1] = -1.0     # y runs downwards in this grid
    fixed = np.arange(2 * (nely + 1))
    free = np.setdiff1d(np.arange(ndof), fixed)

    # density filter (a weighted average over a circle of radius rmin)
    rows, cols, vals = [], [], []
    r = int(np.ceil(rmin)) - 1
    for i in range(nelx):
        for j in range(nely):
            e1 = i * nely + j
            for k in range(max(i - r, 0), min(i + r + 1, nelx)):
                for m in range(max(j - r, 0), min(j + r + 1, nely)):
                    w = rmin - np.hypot(i - k, j - m)
                    if w > 0:
                        rows.append(e1)
                        cols.append(k * nely + m)
                        vals.append(w)
    Hf = sp.csr_matrix((vals, (rows, cols)), shape=(nelx * nely, nelx * nely))
    Hs = np.asarray(Hf.sum(1)).ravel()

    def fe(xphys, p=penal):
        """Solve the FE model; return compliance c = F.u (lower = stiffer) and the element energies."""
        sK = (KE.ravel()[None, :] * (Emin + xphys[:, None] ** p * (E0 - Emin))).ravel()
        K = sp.csr_matrix((sK, (iK, jK)), shape=(ndof, ndof))
        K = (K + K.T) / 2
        U = np.zeros(ndof)
        U[free] = spla.spsolve(K[free][:, free].tocsc(), F[free])
        ue = U[edofmat]
        ce = np.einsum("ij,jk,ik->i", ue, KE, ue)
        return float(((Emin + xphys ** p * (E0 - Emin)) * ce).sum()), ce

    # two fair comparisons with the same amount of material (stiffness simply proportional to x):
    c_thin = fe(np.full(nelx * nely, volfrac), p=1)[0]          # the whole area, 40 % as thick
    bar = np.zeros((nelx, nely))
    h = round(volfrac * nely)
    bar[:, (nely - h) // 2:(nely - h) // 2 + h] = 1.0             # a straight bar, full thickness
    c_bar = fe(bar.ravel(), p=1)[0]

    x = np.full(nelx * nely, volfrac)
    xphys = x.copy()
    hist, shots = [], {}
    for it in range(1, iters + 1):
        c, ce = fe(xphys)
        dc = -penal * (E0 - Emin) * xphys ** (penal - 1) * ce
        dv = np.ones_like(x)
        dc = Hf @ (dc / Hs)
        dv = Hf @ (dv / Hs)
        l1, l2, move = 0.0, 1e9, 0.2                      # optimality criteria update, bisection on volume
        while (l2 - l1) / (l1 + l2) > 1e-3:
            lmid = 0.5 * (l1 + l2)
            xnew = np.clip(x * np.sqrt(np.maximum(-dc, 0) / dv / lmid), np.maximum(0, x - move),
                           np.minimum(1, x + move))
            xp = (Hf @ xnew) / Hs
            l1, l2 = (lmid, l2) if xp.mean() > volfrac else (l1, lmid)
        change = np.abs(xnew - x).max()
        x, xphys = xnew, xp
        hist.append(c)
        if it in snaps:
            shots[it] = xphys.reshape(nelx, nely).T.copy()
        if change < 0.01 and it > 40:
            break
    shots[it] = xphys.reshape(nelx, nely).T.copy()
    grey = float(((xphys > 0.1) & (xphys < 0.9)).mean())
    c_final = fe(xphys, p=1)[0]                       # the final layout judged like the others
    return dict(shots=shots, hist=np.array(hist), iters=it, c_thin=c_thin, c_bar=c_bar, c_final=c_final, grey=grey,
                nelx=nelx, nely=nely, volfrac=volfrac)


def main():
    r = top88()
    print(f"grid 120 x 48, 40 % material, p = 3, filter radius 2 elements: {r['iters']} iterations")
    print("compliance (how much it bends under the load; lower = stiffer), all with 40 % of the material:")
    print(f"  straight bar across the middle  {r['c_bar']:7.1f}   ({r['c_bar'] / r['c_final']:.1f} x the optimum)")
    print(f"  whole area, 40 % as thick       {r['c_thin']:7.1f}   ({r['c_thin'] / r['c_final']:.2f} x)")
    print(f"  topology-optimised              {r['c_final']:7.1f}")
    print(f"grey elements left (0.1 < x < 0.9): {r['grey'] * 100:.1f} %")
    np.savez_compressed(HERE / "top88_bracket.npz", hist=r["hist"], iters=r["iters"],
                        **{f"x{k}": v for k, v in r["shots"].items()})
    print("snapshots at iterations", sorted(r["shots"]), "-> topo/top88_bracket.npz")


if __name__ == "__main__":
    main()
