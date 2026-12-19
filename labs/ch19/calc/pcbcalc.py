"""PCB calculators for Chapter 19 (trace width, resistance, vias, impedance, decoupling).

    python3 labs/ch19/calc/pcbcalc.py      -> prints the worked-example numbers and
                                              writes labs/ch19/results/pcbcalc.json

Every formula is a plain function so that the figure script and the other labs can
import it. Units: SI inside the functions unless the name says _mm, _mil, _nH ...
The microstrip impedance is computed two ways: the Hammerstad closed form that PCB
calculators use, and our own finite-difference solution of Laplace's equation
(section "field solver"), so you can see how far to trust the formula.
"""
import json
import math
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

RHO_CU = 1.72e-8          # copper resistivity at 20 degC, ohm m
ALPHA_CU = 0.00393        # its temperature coefficient, per degC
OZ_M = 34.8e-6            # 1 oz/ft^2 of copper is 34.8 um thick (1.37 mil)
MIL = 25.4e-6             # 1 mil = 0.001 inch, in metres
MU0 = 4e-7 * math.pi
EPS0 = 8.854e-12
C0 = 299_792_458.0
OUT = Path(__file__).resolve().parents[1] / "results"


# ------------------------------------------------------------ trace width --
def ipc2221_area_mil2(current, rise, external=True):
    """Copper cross-section (mil^2) for `current` A at `rise` degC (IPC-2221 chart fit).
    I = k * dT^0.44 * A^0.725, k = 0.048 outer layers, 0.024 inner layers."""
    k = 0.048 if external else 0.024
    return (current / (k * rise ** 0.44)) ** (1 / 0.725)


def ipc2221_width_mm(current, rise, oz=1.0, external=True):
    area = ipc2221_area_mil2(current, rise, external)
    return area / (oz * OZ_M / MIL) * MIL * 1e3


def ipc2221_current(width_mm, oz, rise, external=True):
    k = 0.048 if external else 0.024
    area = (width_mm * 1e-3 / MIL) * (oz * OZ_M / MIL)
    return k * rise ** 0.44 * area ** 0.725


def copper_resistance(length_mm, width_mm, oz=1.0, temp=20.0):
    """DC resistance (ohm) of a copper strip."""
    rho = RHO_CU * (1 + ALPHA_CU * (temp - 20))
    return rho * length_mm * 1e-3 / (width_mm * 1e-3 * oz * OZ_M)


def sheet_resistance(oz=1.0, temp=20.0):
    """Ohms per square: any square of copper, big or small, has this resistance."""
    return RHO_CU * (1 + ALPHA_CU * (temp - 20)) / (oz * OZ_M)


def via_resistance(drill_mm, plating_um=25.0, length_mm=1.6, temp=20.0):
    """Barrel of a plated via: a copper tube of wall `plating_um`."""
    d, t = drill_mm * 1e-3, plating_um * 1e-6
    area = math.pi * (d + t) * t
    return RHO_CU * (1 + ALPHA_CU * (temp - 20)) * length_mm * 1e-3 / area


def via_current(drill_mm, plating_um=25.0, rise=10.0):
    """IPC-2221 inner-layer rule applied to the barrel's cross-section (conservative)."""
    area_mil2 = math.pi * (drill_mm * 1e-3 + plating_um * 1e-6) * plating_um * 1e-6 / MIL ** 2
    return 0.024 * rise ** 0.44 * area_mil2 ** 0.725


# ------------------------------------------------------------- microstrip --
def microstrip_hammerstad(w, h, er):
    """Z0 (ohm) and effective permittivity of a thin microstrip, width w over height h."""
    u = w / h
    if u <= 1:
        eeff = (er + 1) / 2 + (er - 1) / 2 * ((1 + 12 / u) ** -0.5 + 0.04 * (1 - u) ** 2)
        z0 = 60 / math.sqrt(eeff) * math.log(8 / u + u / 4)
    else:
        eeff = (er + 1) / 2 + (er - 1) / 2 * (1 + 12 / u) ** -0.5
        z0 = 120 * math.pi / (math.sqrt(eeff) * (u + 1.393 + 0.667 * math.log(u + 1.444)))
    return z0, eeff


def width_for_z0(z0, h, er):
    """Trace width (same unit as h) that gives z0, by bisection on Hammerstad."""
    lo, hi = 0.01 * h, 20 * h
    for _ in range(80):
        mid = math.sqrt(lo * hi)
        if microstrip_hammerstad(mid, h, er)[0] > z0:
            lo = mid
        else:
            hi = mid
    return mid


# ---- field solver: finite differences on Laplace's equation, div(eps grad V) = 0
def _capacitance(w, h, er, n, half_width, height):
    """Capacitance per metre of a zero-thickness strip at height h over a ground
    plane, inside a grounded box. Returns (C, V grid, x, y)."""
    dx = h / n
    nx = int(round(2 * half_width / dx)) + 1
    ny = int(round(height / dx)) + 1
    x = (np.arange(nx) - (nx - 1) / 2) * dx
    y = np.arange(ny) * dx
    # permittivity of each cell (between nodes): dielectric below y = h
    yc = (y[:-1] + y[1:]) / 2
    eps_cell = np.where(yc < h - 1e-12, er, 1.0)[None, :].repeat(nx - 1, axis=0)
    # edge permittivity = mean of the two cells that share the edge
    ex = np.zeros((nx - 1, ny))                    # horizontal edges (i,j)-(i+1,j)
    ex[:, 1:-1] = (eps_cell[:, :-1] + eps_cell[:, 1:]) / 2
    ex[:, 0], ex[:, -1] = eps_cell[:, 0] / 2, eps_cell[:, -1] / 2
    ey = np.zeros((nx, ny - 1))                    # vertical edges (i,j)-(i,j+1)
    ey[1:-1, :] = (eps_cell[:-1, :] + eps_cell[1:, :]) / 2
    ey[0, :], ey[-1, :] = eps_cell[0, :] / 2, eps_cell[-1, :] / 2
    jt = int(round(h / dx))
    strip = np.abs(x) <= w / 2 + 1e-12
    fixed = np.zeros((nx, ny), bool)
    fixed[0, :] = fixed[-1, :] = fixed[:, 0] = fixed[:, -1] = True
    fixed[strip, jt] = True
    v_fixed = np.zeros((nx, ny))
    v_fixed[strip, jt] = 1.0
    idx = -np.ones((nx, ny), int)
    free = ~fixed
    idx[free] = np.arange(free.sum())
    rows, cols, vals = [], [], []
    rhs = np.zeros(free.sum())
    diag = np.zeros(free.sum())
    for (di, dj, e) in ((1, 0, ex), (-1, 0, None), (0, 1, ey), (0, -1, None)):
        if di == 1:
            a, b, ee = (slice(0, nx - 1), slice(None)), (slice(1, nx), slice(None)), ex
        elif di == -1:
            a, b, ee = (slice(1, nx), slice(None)), (slice(0, nx - 1), slice(None)), ex
        elif dj == 1:
            a, b, ee = (slice(None), slice(0, ny - 1)), (slice(None), slice(1, ny)), ey
        else:
            a, b, ee = (slice(None), slice(1, ny)), (slice(None), slice(0, ny - 1)), ey
        ia, ib = idx[a], idx[b]
        fa, fb = free[a], free[b]
        m = fa
        np.add.at(diag, ia[m], ee[m])
        mm = fa & fb
        rows.append(ia[mm]); cols.append(ib[mm]); vals.append(-ee[mm])
        mf = fa & ~fb
        np.add.at(rhs, ia[mf], ee[mf] * v_fixed[b][mf])
    rows.append(np.arange(free.sum())); cols.append(np.arange(free.sum())); vals.append(diag)
    A = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(free.sum(),) * 2)
    v = v_fixed.copy()
    v[free] = spla.spsolve(A, rhs)
    # energy method: C = eps0 * sum over edges of eps_edge * (dV)^2   (V = 1)
    energy = (ex * np.diff(v, axis=0) ** 2).sum() + (ey * np.diff(v, axis=1) ** 2).sum()
    return EPS0 * energy, v, x, y


def microstrip_fd(w, h, er, n=24, box=20):
    """Z0 and eps_eff from two field solutions: with the dielectric, and in air.
    n = grid points per substrate height, box = size of the grounded box in h."""
    half_width, height = w / 2 + box * h, box * h
    c, v, x, y = _capacitance(w, h, er, n, half_width, height)
    c_air, *_ = _capacitance(w, h, 1.0, n, half_width, height)
    z0 = 1 / (C0 * math.sqrt(c * c_air))
    return z0, c / c_air, (v, x, y)


# ------------------------------------------------------------ decoupling --
def cap_impedance(f, c, esr, esl):
    """|Z| of a real capacitor: ESR in series with ESL and C."""
    w = 2 * np.pi * np.asarray(f, float)
    return np.abs(esr + 1j * (w * esl - 1 / (w * c)))


def self_resonance(c, esl):
    return 1 / (2 * math.pi * math.sqrt(c * esl))


# ------------------------------------------------------------ odds and ends --
def wire_field_uT(current, r_mm):
    """Magnetic flux density (uT) at r from a long straight conductor."""
    return MU0 * current / (2 * math.pi * r_mm * 1e-3) * 1e6


def knee_frequency(rise_ns):
    """Highest frequency that matters in an edge: f = 0.35 / t_rise."""
    return 0.35 / (rise_ns * 1e-9)


def wavelength_mm(f, eeff):
    return C0 / (f * math.sqrt(eeff)) * 1e3


def spike_volts(l_nh, di_amps, dt_ns):
    """V = L di/dt for a loop inductance in nH."""
    return l_nh * 1e-9 * di_amps / (dt_ns * 1e-9)


# ------------------------------------------------------------------ main --
def main():
    r = {}
    # 1. the 60 A strip of PM-19 (IPC-2221, outer layers, 30 degC rise)
    r["ipc_area_mil2_60A_30C"] = ipc2221_area_mil2(60, 30)
    r["ipc_width_mm_60A_30C_2oz"] = ipc2221_width_mm(60, 30, 2)
    r["ipc_width_mm_60A_30C_1oz"] = ipc2221_width_mm(60, 30, 1)
    r["ipc_width_mm_60A_10C_2oz"] = ipc2221_width_mm(60, 10, 2)
    r["ipc_width_mm_3A_10C_1oz"] = ipc2221_width_mm(3, 10, 1)
    r["ipc_width_mm_3A_10C_2oz"] = ipc2221_width_mm(3, 10, 2)
    r["sheet_mohm_1oz"] = sheet_resistance(1) * 1e3
    r["sheet_mohm_2oz"] = sheet_resistance(2) * 1e3
    # VBAT side: J2 pad to shunt pad ~14.5 mm long, ~16 mm wide strip, two layers of 2 oz
    rv = copper_resistance(14.5, 16.0, 2) / 2
    r["strip_mohm_one_side"] = rv * 1e3
    r["strip_mV_60A_both_sides"] = 2 * rv * 60 * 1e3
    r["strip_W_60A_both_sides"] = 2 * rv * 60 ** 2
    r["strip_mohm_one_side_80C"] = copper_resistance(14.5, 16.0, 2, 80) / 2 * 1e3
    # Kelvin: 2 mm of 1 mm-wide 2 oz copper in the sense path
    rk = copper_resistance(2.0, 1.0, 2)
    r["kelvin_err_mohm"] = rk * 1e3
    r["kelvin_err_mV_60A"] = rk * 60 * 1e3
    r["kelvin_err_pct"] = rk / 0.5e-3 * 100
    # shunt
    r["shunt_W_60A"] = 60 ** 2 * 0.5e-3
    r["shunt_W_40A"] = 40 ** 2 * 0.5e-3
    r["shunt_rise_60A_K"] = r["shunt_W_60A"] * 8.0       # Rthi 8 K/W, element to terminals
    # vias: 0.4 mm drill, 25 um plating, 1.6 mm board
    r["via04_mohm"] = via_resistance(0.4) * 1e3
    r["via04_A_10C"] = via_current(0.4, rise=10)
    r["via03_A_10C"] = via_current(0.3, rise=10)
    r["via04_mW_at_1A5"] = via_resistance(0.4) * 1.5 ** 2 * 1e3
    # microstrip: 2-layer 1.6 mm board (h = 1.51 mm under 2 oz) and a 4-layer 0.2 mm prepreg
    er = 4.5
    for name, h in (("2layer", 1.51), ("4layer", 0.2)):
        w50 = width_for_z0(50, h, er)
        zh, eh = microstrip_hammerstad(w50, h, er)
        zf, ef, _ = microstrip_fd(w50 * 1e-3, h * 1e-3, er)
        r[f"w50_mm_{name}"] = w50
        r[f"z0_hammerstad_{name}"] = zh
        r[f"z0_fd_{name}"] = zf
        r[f"eeff_{name}"] = eh
        r[f"eeff_fd_{name}"] = ef
    # how the field solution converges as the grid gets finer and the box bigger
    w = r["w50_mm_2layer"] * 1e-3
    r["fd_convergence"] = [[n, box, microstrip_fd(w, 1.51e-3, er, n, box)[0]]
                           for n, box in ((8, 10), (16, 10), (24, 20), (32, 25))]
    z, e = microstrip_hammerstad(0.25, 1.51, er)
    r["z0_0p25mm_on_1p6"] = z
    r["Lper_nH_per_mm_0p25"] = z * math.sqrt(e) / C0 * 1e9 * 1e-3
    r["gps_lambda_mm"] = wavelength_mm(1575.42e6, r["eeff_2layer"])
    r["knee_MHz_5ns"] = knee_frequency(5) / 1e6
    r["knee_MHz_1ns"] = knee_frequency(1) / 1e6
    # decoupling capacitors (ESL with mounting ~1 nH for 0603, ~1.2 nH for 1210)
    r["srf_MHz_100n_0603"] = self_resonance(100e-9, 1.0e-9) / 1e6
    r["srf_MHz_1u_0603"] = self_resonance(1e-6, 1.0e-9) / 1e6
    r["srf_MHz_22u_1210"] = self_resonance(22e-6, 1.2e-9) / 1e6
    # buck hot loop: 3 A switched in 5 ns through 5 nH and through 15 nH
    r["spike_V_5nH"] = spike_volts(5, 3, 5)
    r["spike_V_15nH"] = spike_volts(15, 3, 5)
    # magnetic field of the 60 A strip at the compass
    for d in (20, 50, 100, 200):
        r[f"B_uT_60A_{d}mm"] = wire_field_uT(60, d)
    OUT.mkdir(exist_ok=True)
    (OUT / "pcbcalc.json").write_text(json.dumps(r, indent=1))
    for k, v in r.items():
        print(f"{k:28s} {v:10.4g}" if not isinstance(v, list) else f"{k:28s} {v}")


if __name__ == "__main__":
    main()
