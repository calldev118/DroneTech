"""How big must a CFD mesh be? (Section 6.9, Worked example 6.11)

    python3 mesh_size.py

1. First-cell height for y+ = 1 on RD-3's wing (needed by RANS turbulence
   models that resolve the viscous sublayer).
2. A rough cell count and memory for a 2D airfoil and a 3D half-aircraft mesh.
3. Why direct numerical simulation (DNS) is out of reach: cells ~ Re^(9/4).

All counts are order-of-magnitude estimates; the assumptions are printed.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import aero  # noqa: E402


def first_cell(v, x, yplus=1.0, nu=None, rho=aero.RHO0):
    nu = nu or aero.nu_air(15)
    re_x = v * x / nu
    cf = 0.0592 * re_x ** -0.2                   # local turbulent skin friction
    tau_w = cf * 0.5 * rho * v ** 2
    u_tau = math.sqrt(tau_w / rho)
    return {"re_x": re_x, "cf": cf, "tau_w": tau_w, "u_tau": u_tau,
            "y": yplus * nu / u_tau}


def growth_layers(y1, height, ratio=1.15):
    """Number of cells from y1 to 'height' when each cell is 'ratio' times the last."""
    n, y, h = 0, y1, 0.0
    while h < height:
        h += y
        y *= ratio
        n += 1
    return n


def main():
    v, c = aero.RD3_V_CRUISE, aero.RD3_CHORD
    r = first_cell(v, c)
    print(f"1. RD-3 wing, {v} m/s, x = chord {c} m: Re_x {r['re_x']:,.0f}, local Cf "
          f"{r['cf']:.5f}")
    print(f"   wall shear {r['tau_w']:.3f} Pa, friction velocity {r['u_tau']:.3f} m/s")
    print(f"   first cell for y+ = 1: {r['y'] * 1e6:.1f} micrometres "
          f"(a human hair is about 70)")
    n_bl = growth_layers(r["y"], 0.0076)         # cover the 7.6 mm turbulent layer
    n_far = growth_layers(r["y"], 20 * c)        # out to 20 chords
    print(f"   cells across the boundary layer (growth 1.15): {n_bl}; out to 20 chords: {n_far}")

    around, normal = 400, n_far
    cells2d = around * normal
    print(f"\n2. 2D airfoil C-mesh: {around} cells round the airfoil and wake x {normal} "
          f"outwards = {cells2d:,} cells")
    span_cells = 120
    wing3d = cells2d * span_cells
    total3d = wing3d * 3                         # fuselage, tail, refinement: x3 (guess)
    print(f"   3D half wing: x {span_cells} spanwise = {wing3d / 1e6:.1f} million cells; "
          f"with fuselage and tail about {total3d / 1e6:.0f} million")
    kb = 1.5                                     # RANS solver memory per cell (typical 1-2 kB)
    print(f"   memory at about {kb} kB per cell: 2D {cells2d * kb / 1e6:.2f} GB, "
          f"3D {total3d * kb / 1e6:.0f} GB (your laptop has 16 GB)")
    cpu_us, iters, cores = 2.0, 2000, 16         # microseconds per cell-iteration per core
    hours = total3d * iters * cpu_us * 1e-6 / 3600 / cores
    print(f"   time: {iters} iterations x {cpu_us} us per cell per core on {cores} cores "
          f"= about {hours:.1f} hours for one angle of attack")

    re = v * c / aero.nu_air(15)
    dns = re ** 2.25
    print(f"\n3. DNS of the wing section: cells ~ Re^(9/4) = {re:,.0f}^2.25 = {dns:.1e} "
          f"(about {dns / total3d:.0e} times the RANS mesh)")


if __name__ == "__main__":
    main()
