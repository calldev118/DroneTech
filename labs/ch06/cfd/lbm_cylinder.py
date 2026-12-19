"""A real (small) CFD run: flow past a cylinder with the lattice Boltzmann method.

    python3 lbm_cylinder.py              # about a minute; saves results/cylinder.npz
    python3 lbm_cylinder.py --re 40      # steady twin vortices, no shedding

The lattice Boltzmann method (LBM) does not solve the Navier-Stokes equations
directly. It tracks how many fluid "particles" move in each of nine directions
on a square grid, lets them stream to the next cell and relax towards
equilibrium ("collide"). On average this reproduces the Navier-Stokes
equations for slow (low-Mach) flow, with a viscosity set by the relaxation
time tau. It is short enough to read in one sitting, which is why we use it.

Above a Reynolds number of about 47 the wake behind a cylinder becomes
unsteady and sheds vortices alternately from the top and bottom: the Karman
vortex street. The program measures the shedding frequency and the Strouhal
number St = f D / U (experiments: about 0.17-0.2).
"""
import argparse
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
# D2Q9 lattice: rest, then the 4 straight and 4 diagonal neighbours
CX = np.array([0, 1, 0, -1, 0, 1, -1, -1, 1])
CY = np.array([0, 0, 1, 0, -1, 1, 1, -1, -1])
W = np.array([4 / 9] + [1 / 9] * 4 + [1 / 36] * 4)
OPP = np.array([0, 3, 4, 1, 2, 7, 8, 5, 6])          # opposite direction of each


def equilibrium(rho, ux, uy):
    cx = CX.astype(ux.dtype)[:, None, None]
    cy = CY.astype(ux.dtype)[:, None, None]
    cu = 3 * (cx * ux + cy * uy)
    usq = 1.5 * (ux ** 2 + uy ** 2)
    return rho * W.astype(ux.dtype)[:, None, None] * (1 + cu + 0.5 * cu ** 2 - usq)


def run(re=120, nx=384, ny=128, d=16, u_in=0.1, steps=12000, save_every=100):
    nu = u_in * d / re                                # lattice viscosity
    tau = 3 * nu + 0.5                                # relaxation time
    cx0, cy0 = nx // 5, ny // 2
    X, Y = np.meshgrid(np.arange(nx), np.arange(ny))
    solid = (X - cx0) ** 2 + (Y - cy0) ** 2 <= (d / 2) ** 2

    rho = np.ones((ny, nx), np.float32)
    ux = (u_in * (1 + 1e-3 * np.sin(2 * np.pi * Y / ny))).astype(np.float32)   # tiny nudge
    uy = np.zeros((ny, nx), np.float32)
    f = equilibrium(rho, ux, uy).astype(np.float32)
    cxf, cyf = CX.astype(np.float32)[:, None, None], CY.astype(np.float32)[:, None, None]
    probe = (cy0 + d // 2, cx0 + 3 * d)               # a point in the wake
    trace, snaps = [], []
    for it in range(steps):
        # outflow: copy the last-but-one column (zero gradient)
        f[:, :, -1] = f[:, :, -2]
        # macroscopic quantities
        rho = f.sum(axis=0)
        ux = (f * cxf).sum(axis=0) / rho
        uy = (f * cyf).sum(axis=0) / rho
        # inflow: fixed velocity at the left edge
        ux[:, 0], uy[:, 0], rho[:, 0] = u_in, 0.0, 1.0
        feq = equilibrium(rho, ux, uy)
        f[:, :, 0] = feq[:, :, 0]
        # collide (BGK), then bounce back from the cylinder (no-slip wall)
        fpost = f - (f - feq) / tau
        fpost[:, solid] = f[OPP][:, solid]
        # stream: every population moves one cell along its direction (periodic in y)
        for k in range(9):
            f[k] = np.roll(fpost[k], (CY[k], CX[k]), axis=(0, 1))
        trace.append(uy[probe])
        if it % save_every == 0 and it >= steps - 40 * save_every:
            snaps.append(vorticity(ux, uy, solid))
    trace = np.array(trace)
    tail = trace[steps // 2:]
    spec = np.abs(np.fft.rfft(tail - tail.mean()))
    freqs = np.fft.rfftfreq(len(tail))                # cycles per time step
    k = int(np.argmax(spec[1:]) + 1)
    st = freqs[k] * d / u_in
    return {"re": re, "nu": nu, "tau": tau, "nx": nx, "ny": ny, "d": d, "u": u_in,
            "solid": solid, "ux": ux, "uy": uy, "vort": vorticity(ux, uy, solid),
            "snaps": np.array(snaps), "trace": trace, "st": st,
            "amp": float(np.std(tail))}


def vorticity(ux, uy, solid):
    w = (np.roll(uy, -1, axis=1) - np.roll(uy, 1, axis=1)) / 2 - \
        (np.roll(ux, -1, axis=0) - np.roll(ux, 1, axis=0)) / 2
    w[solid] = np.nan
    return w


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--re", type=float, default=120)
    ap.add_argument("--steps", type=int, default=12000)
    args = ap.parse_args()
    r = run(re=args.re, steps=args.steps)
    print(f"grid {r['nx']} x {r['ny']} cells, cylinder {r['d']} cells across, "
          f"Re {r['re']:.0f}, relaxation time tau {r['tau']:.4f}")
    if r["amp"] < 1e-4:
        print("wake is steady: no vortex shedding at this Reynolds number")
    else:
        st_exp = 0.212 - 4.5 / r["re"]                  # Roshko (1954), 50 < Re < 150
        print(f"vortex shedding: Strouhal number St = f D / U = {r['st']:.3f} "
              f"(experiments at this Re: {st_exp:.3f}; the narrow channel adds a little)")
    out = HERE / "results"
    out.mkdir(exist_ok=True)
    np.savez_compressed(out / f"cylinder_re{int(args.re)}.npz",
                        **{k: v for k, v in r.items() if isinstance(v, np.ndarray)},
                        st=r["st"], re=r["re"], d=r["d"], u=r["u"])
    print(f"saved results/cylinder_re{int(args.re)}.npz")


if __name__ == "__main__":
    main()
