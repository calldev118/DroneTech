"""Lab 37.1: how a helicopter rotor is controlled, and what happens when it descends.

Run:  tools/venv/bin/python labs/ch37/rotor_lab.py      (under 2 s)

1. Swashplate: the 120-degree three-servo mixing (CCPM) and its inverse.
2. Flapping: a blade driven by cyclic pitch, simulated; its response lags by 90 degrees
   when its flap frequency equals the rotor speed, as an RLC circuit at resonance.
3. Axial flight: induced velocity from momentum theory and Johnson's vortex ring state
   model (NASA/TP-2005-213477, Tables 3 and 4), for vertical flight (no forward speed).
4. Descent limits and autorotation for RD-2, RD-3Q's lift rotors, a helicopter and the
   V-22 (Chapter 7's table), and a paper rotor the reader can drop and time.
5. Hover power: one big rotor against four small ones for the same weight.
Writes results/rotor.json and results/rotor.npz (Worked examples 37.1 to 37.5,
Figures 37.2, 37.4 and 37.5).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

import rd3q as Q

sys.path.insert(0, str(Q.ROOT / "labs" / "ch07" / "momentum"))
import momentum as MOM                               # noqa: E402  Chapter 7's machines

rotor = Q.rotor
HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO = rotor.G, rotor.RHO0


# ------------------------------------------------------------------ 1 swashplate (CCPM 120)
SERVO_AZ = (0.0, 120.0, 240.0)          # servo positions around the swashplate, deg


def ccpm_matrix():
    """Servo heights h_i (deg of blade pitch) from collective c, and cyclic a, b:
    h_i = c + a cos(psi_i) + b sin(psi_i). Same algebra as a three-phase (Clarke) transform."""
    return np.array([[1.0, math.cos(math.radians(p)), math.sin(math.radians(p))]
                     for p in SERVO_AZ])


def ccpm(collective, a, b):
    return ccpm_matrix() @ np.array([collective, a, b])


# ------------------------------------------------------------------ 2 flapping
def flap_rhs(psi, y, gamma, nu2, th0, th1s, lam):
    """Centrally hinged (nu2 = 1) or stiff/offset (nu2 > 1) blade in hover, untwisted,
    uniform inflow lam; azimuth psi is the time variable (Omega t)."""
    beta, dbeta = y
    theta = th0 + th1s * math.sin(psi)
    return [dbeta, gamma * (theta / 8 - lam / 6) - gamma / 8 * dbeta - nu2 * beta]


def flapping(gamma=8.0, nu=1.0, th0=math.radians(8), th1s=math.radians(2), lam=0.05, revs=6):
    psi = np.linspace(0, 2 * math.pi * revs, 1200 * revs + 1)
    sol = solve_ivp(flap_rhs, (psi[0], psi[-1]), [0.0, 0.0], t_eval=psi, max_step=0.01,
                    args=(gamma, nu * nu, th0, th1s, lam), rtol=1e-8, atol=1e-10)
    beta = sol.y[0]
    last = psi >= psi[-1] - 2 * math.pi
    ps, b = psi[last], beta[last]
    i_max = int(np.argmax(b))
    lag = math.degrees((ps[i_max] - math.pi / 2) % (2 * math.pi))   # pitch peaks at 90 deg
    amp = 0.5 * (b.max() - b.min())
    phase_theory = math.degrees(math.atan2(gamma / 8, nu * nu - 1))
    amp_theory = th1s * (gamma / 8) / math.hypot(nu * nu - 1, gamma / 8)
    coning = gamma * (th0 / 8 - lam / 6) / (nu * nu)
    return dict(gamma=gamma, nu=nu, lag_deg=round(lag, 1), lag_theory=round(phase_theory, 1),
                amp_deg=round(math.degrees(amp), 3), amp_theory=round(math.degrees(amp_theory), 3),
                coning_deg=round(math.degrees(float(b.mean())), 2),
                coning_theory=round(math.degrees(coning), 2)), (psi, beta)


# ------------------------------------------------------------------ 3 axial flight
def v_momentum(vz):
    """Induced velocity / vh from momentum theory, vz / vh (+ climb, - descent).
    Normal working state for vz > -2 (extended into descent), windmill brake below -2."""
    if vz >= -2.0:
        return -vz / 2 + math.sqrt(vz * vz / 4 + 1)
    return -vz / 2 - math.sqrt(vz * vz / 4 - 1)


def _dv_mom(vz, h=1e-6):
    return (v_momentum(vz + h) - v_momentum(vz - h)) / (2 * h)


# Johnson, Table 4 (velocities / vh), axial flight (Vx = 0)
VZA, VZB = -1.5, -2.1
VZD, VZN, VPN, VZX, VPX, VZE = -0.2, -0.45, 0.85, -1.5, 1.25, -2.0


def _baseline_coeffs():
    """v = b Vz + c Vz^2 + d Vz^3 between VzB and VzA: momentum v and slope at A, v at B."""
    m = np.array([[VZA, VZA ** 2, VZA ** 3], [1, 2 * VZA, 3 * VZA ** 2], [VZB, VZB ** 2, VZB ** 3]])
    rhs = np.array([v_momentum(VZA), _dv_mom(VZA), v_momentum(VZB)])
    return np.linalg.solve(m, rhs)


BASE = _baseline_coeffs()


def v_base(vz):
    if VZB < vz < VZA:
        b, c, d = BASE
        return b * vz + c * vz ** 2 + d * vz ** 3
    return v_momentum(vz)


def dv_base(vz, h=1e-6):
    return (v_base(vz + h) - v_base(vz - h)) / (2 * h)


def _cubic(conds):
    """Coefficients a..d of a + b x + c x^2 + d x^3 from (kind, x, value) conditions."""
    rows, rhs = [], []
    for kind, x, val in conds:
        if kind == "v":
            rows.append([1, x, x * x, x ** 3])
        elif kind == "s":
            rows.append([0, 1, 2 * x, 3 * x * x])
        else:                                       # "a": the constant term itself
            rows.append([1, 0, 0, 0])
        rhs.append(val)
    return np.linalg.solve(np.array(rows, float), np.array(rhs, float))


def _delta_pieces():
    dn = VPN - (VZN + v_base(VZN))                  # extra total inflow at N
    dx = VPX - (VZX + v_base(VZX))                  # ... and at X
    sn, sx = -(1 + dv_base(VZN)), -(1 + dv_base(VZX))
    p1 = _cubic([("v", VZD, 0), ("s", VZD, 0), ("v", VZN, dn), ("s", VZN, sn)])
    p2 = _cubic([("v", VZN, dn), ("s", VZN, sn), ("v", VZX, dx), ("s", VZX, sx)])
    p3 = _cubic([("v", VZX, dx), ("s", VZX, sx), ("v", VZE, 0), ("a", 0, 0)])
    return p1, p2, p3


PIECES = _delta_pieces()


def v_johnson(vz):
    """Induced velocity / vh with Johnson's VRS increment (axial flight)."""
    v = v_base(vz)
    if VZE < vz < VZD:
        p = PIECES[0] if vz >= VZN else (PIECES[1] if vz >= VZX else PIECES[2])
        v += p[0] + p[1] * vz + p[2] * vz ** 2 + p[3] * vz ** 3
    return v


def axial():
    vz = np.linspace(-3.0, 1.0, 801)
    vm = np.array([v_momentum(x) for x in vz])
    vj = np.array([v_johnson(x) for x in vz])
    tot = vz + vj
    slope = np.gradient(tot, vz)
    unstable = vz[(slope < 0) & (vz < 0)]
    # ideal autorotation: Vz + v = 0 (zero induced + climb power)
    k = np.where((tot[:-1] <= 0) & (tot[1:] > 0))[0][0]        # vz rising through it
    auto = float(np.interp(0.0, [tot[k], tot[k + 1]], [vz[k], vz[k + 1]]))
    return dict(unstable=(round(float(unstable.min()), 2), round(float(unstable.max()), 2)),
                ideal_autorotation=round(auto, 2),
                v_at=dict({f"{x:+.2f}": round(v_johnson(x), 3) for x in (-0.45, -1.0, -1.5, -2.5)})), \
        (vz, vm, vj)


# ------------------------------------------------------------------ 4 descent limits
def vh(mass, n_rotors, d, g=G, rho=RHO):
    return math.sqrt(mass * g / n_rotors / (2 * rho * math.pi * d * d / 4))


ROUGH, UNSTABLE, AUTO = 0.23, (0.5, 1.5), 1.8      # Johnson: roughness, instability, autorot.


def paper_rotor(blade_l=0.08, blade_w=0.025, body=(0.025, 0.07), gsm=80.0, clip_g=0.5):
    """A paper rotor: two blades and a folded body of 80 g/m^2 paper, a paper clip as ballast
    (weigh yours). It falls at about 1.8 vh once it spins (Johnson: V/vh about 1.8)."""
    paper_g = (2 * blade_l * blade_w + body[0] * body[1]) * gsm
    m = (paper_g + clip_g) / 1000
    r = blade_l + blade_w / 2
    v_h = vh(m, 1, 2 * r)
    return dict(mass_g=round(m * 1000, 2), radius_m=round(r, 4), vh=round(v_h, 3),
                v_descent=round(AUTO * v_h, 2), t_2m=round(2.0 / (AUTO * v_h), 1),
                cd_equiv=round((2 / AUTO) ** 2, 2))


def limits():
    rows = {}
    for name, m, g, rho, n, d in MOM.MACHINES:
        if "Mars" in name:
            continue
        rows[name] = vh(m, n, d, g, rho)
    rows["RD-3Q lift rotors"] = vh(Q.mass(), 4, Q.D_LIFT)
    rows["RD-2 (v4, 1.90 kg)"] = vh(1.9016, 4, rotor.RD2_D)
    out = {}
    for k, v in rows.items():
        out[k] = dict(vh=round(v, 2), rough_from=round(ROUGH * v, 2),
                      unstable=(round(UNSTABLE[0] * v, 2), round(UNSTABLE[1] * v, 2)),
                      autorotation=round(AUTO * v, 1), fpm_rough=round(ROUGH * v * 196.85))
    return out


# ------------------------------------------------------------------ 5 one rotor or four
def one_vs_four(mass=1.9016, d_heli=0.80, fm_heli=0.70, tail=0.10):
    w = mass * G
    a4 = 4 * math.pi * rotor.RD2_D ** 2 / 4
    a1 = math.pi * d_heli ** 2 / 4
    p4 = rotor.ideal_power(w, a4) / 0.69                     # RD-2's measured FM (Ch 7)
    p1 = rotor.ideal_power(w, a1) / fm_heli * (1 + tail)    # tail rotor ~10 % (ASSUMED)
    return dict(disc_loading_quad=round(w / a4, 1), disc_loading_heli=round(w / a1, 1),
                p_quad=round(p4, 1), p_heli=round(p1, 1), ratio=round(p1 / p4, 3))


def main():
    OUT.mkdir(exist_ok=True)
    res = {}
    res["ccpm"] = dict(matrix=np.round(ccpm_matrix(), 4).tolist(),
                       collective_only=np.round(ccpm(8.0, 0, 0), 2).tolist(),
                       cyclic_fwd_2=np.round(ccpm(8.0, 2.0, 0), 2).tolist(),
                       cyclic_right_2=np.round(ccpm(8.0, 0, 2.0), 2).tolist(),
                       inverse_check=np.round(np.linalg.solve(ccpm_matrix(), ccpm(8.0, 2.0, -1.0)),
                                              6).tolist())
    flaps, curves = [], {}
    for gamma, nu in ((8.0, 1.0), (8.0, 1.05), (4.0, 1.0), (4.0, 1.15), (8.0, 1.15)):
        r, (psi, beta) = flapping(gamma, nu)
        flaps.append(r)
        curves[f"g{gamma:.0f}_n{nu:.2f}"] = beta
    res["flapping"] = flaps
    ax, (vz, vm, vj) = axial()
    res["axial"] = ax
    res["limits"] = limits()
    res["paper_rotor"] = paper_rotor()
    res["one_vs_four"] = one_vs_four()
    (OUT / "rotor.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "rotor.npz", psi=psi, vz=vz, v_mom=vm, v_vrs=vj,
                        **{f"beta_{k}": v for k, v in curves.items()})
    print(json.dumps(res, indent=1)[:4000])


if __name__ == "__main__":
    main()
