"""Lab 37.5: coaxial, tri- and bicopters, heavy-lift redundancy and tethered power.

Run:  tools/venv/bin/python labs/ch37/multi_lab.py      (about 5 s)

1. Coaxial rotors by momentum theory: two stream tubes, the lower rotor working partly in
   the upper rotor's contracted wake (area A/2); its induced power against two isolated
   rotors, and the coplanar limit (sqrt 2).
2. Tricopter and bicopter: the tilt that cancels the rotor torque, and the yaw authority a
   tilting rotor gives against a quad's reaction-torque yaw.
3. Redundancy: the available control authority index (ACAI, Chapter 24) of quad, hexa,
   octo, coaxial X8 and Y6 layouts, all rotors and with each single rotor failed, for
   T/W 2; and the T/W each needs to keep full control after one failure.
4. Tethered power: copper mass, loss and voltage for a 1.2 kW drone at 100 m, at 48, 200,
   400 and 800 V; why tethers run at hundreds of volts.
Writes results/multi.json (Worked examples 37.16 to 37.19, Figures 37.14 and 37.16).
"""
import json
import math
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

import rd3q as Q

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO = Q.G, Q.RHO0


# ------------------------------------------------------------------ 1 coaxial
def coaxial(t=10.0, d=Q.D_LIFT):
    """Upper rotor: ordinary momentum theory. Lower rotor (equal thrust): inner half of its
    disc in the upper wake (speed 2 v_u far below the upper rotor), outer half in still air;
    one uniform pressure jump across the lower disc (ASSUMED areas A/2 + A/2)."""
    a = math.pi * d * d / 4
    vu = math.sqrt(t / (2 * RHO * a))
    p_u = t * vu
    u0 = 2 * vu                                        # inner tube arrives at 2 v_u

    def lower(wo):
        wi = math.sqrt(wo * wo + u0 * u0)              # same pressure jump on both tubes
        ui, uo = (u0 + wi) / 2, wo / 2                 # disc speed = mean of far speeds
        thrust = RHO * a / 2 * (ui * (wi - u0) + uo * wo)
        power = RHO * a / 2 * (ui * 0.5 * (wi * wi - u0 * u0) + uo * 0.5 * wo * wo)
        return thrust, power

    wo = brentq(lambda w: lower(w)[0] - t, 1e-6, 10 * vu)
    t_l, p_l = lower(wo)
    p_iso = 2 * p_u
    p_coplanar = (2 * t) ** 1.5 / math.sqrt(2 * RHO * a)
    return dict(thrust_each=t, vh=round(vu, 3), p_upper=round(p_u, 2), p_lower=round(p_l, 2),
                kappa_int=round((p_u + p_l) / p_iso, 4), lower_over_upper=round(p_l / p_u, 3),
                coplanar=round(p_coplanar / p_iso, 4))


# ------------------------------------------------------------------ 2 tri and bi
def tricopter(m=1.9, arm_tail=0.30, c=0.0163, tilt_max=30.0):
    """Two front rotors spinning opposite ways cancel; the tail rotor's torque is left and
    is cancelled by tilting it: T_tail sin(delta) l = Q_tail."""
    t_tail = m * G / 3
    q_tail = c * t_tail
    delta = math.degrees(math.asin(q_tail / (t_tail * arm_tail)))
    yaw_tilt = t_tail * math.sin(math.radians(tilt_max)) * arm_tail - q_tail
    # a quad of the same mass: yaw torque from a +-30 % thrust split, c x dT x 4
    yaw_quad = 4 * c * 0.3 * m * G / 4
    return dict(trim_tilt_deg=round(delta, 2), yaw_tilt_nm=round(yaw_tilt, 3),
                yaw_quad_nm=round(yaw_quad, 3), ratio=round(yaw_tilt / yaw_quad, 1))


# ------------------------------------------------------------------ 3 redundancy
def acai(B, f_max, Gv):
    """Same algorithm as Chapter 24's acai() (labs/ch24/rd2adv/ftc.py): distance from the
    hover demand to the nearest face of the set of reachable [thrust, moments]."""
    n, m = B.shape
    c = 0.5 * f_max * B.sum(axis=1)
    best = np.inf
    for S in combinations(range(m), n - 1):
        u, s, vt = np.linalg.svd(B[:, S].T)
        if s[-1] < 1e-9 * s[0]:
            continue
        xi = vt[-1]
        h = 0.5 * f_max * np.abs(xi @ B).sum()
        best = min(best, h - abs(xi @ (Gv - c)))
    return float(best)


def layout(name, arm=0.3, c=0.0163):
    """Columns [1, y, -x, -c*spin] per rotor: thrust, roll, pitch, yaw (z up, spin +1 CCW)."""
    if name == "quad X":
        az, sp = [45, 135, 225, 315], [1, -1, 1, -1]
    elif name == "hexa PNPNPN":
        az, sp = [0, 60, 120, 180, 240, 300], [1, -1, 1, -1, 1, -1]
    elif name == "hexa PPNNPN":
        az, sp = [0, 60, 120, 180, 240, 300], [1, 1, -1, -1, 1, -1]
    elif name == "octo":
        az, sp = list(range(0, 360, 45)), [1, -1] * 4
    elif name == "coaxial X8":
        az, sp = [45, 45, 135, 135, 225, 225, 315, 315], [1, -1, -1, 1, 1, -1, -1, 1]
    elif name == "Y6":
        az, sp = [0, 0, 120, 120, 240, 240], [1, -1, 1, -1, 1, -1]
    B = np.array([[1.0, arm * math.sin(math.radians(a)), -arm * math.cos(math.radians(a)),
                   -c * s] for a, s in zip(az, sp)]).T
    eff = np.ones(len(az))
    if name in ("coaxial X8", "Y6"):                   # lower rotor works in the upper wake:
        cx = coaxial()                                 # same power gives (P_u/P_l)^(2/3) thrust
        eff[1::2] = (cx["p_upper"] / cx["p_lower"]) ** (2 / 3)
    return B * eff, len(az)


def redundancy(m=10.0, tw=2.0):
    out = {}
    w = m * G
    Gv = np.array([w, 0, 0, 0])
    for name in ("quad X", "hexa PNPNPN", "hexa PPNNPN", "octo", "coaxial X8", "Y6"):
        B, n = layout(name)
        f_max = tw * w / n
        full = acai(B, f_max, Gv)
        lost = [acai(np.delete(B, k, axis=1), f_max, Gv) for k in range(n)]
        # smallest T/W (same motors) for which every single failure keeps ACAI > 0
        need = None
        for tw2 in np.arange(1.2, 5.01, 0.05):
            f2 = tw2 * w / n
            if min(acai(np.delete(B, k, axis=1), f2, Gv) for k in range(n)) > 1e-6:
                need = round(float(tw2), 2)
                break
        out[name] = dict(n=n, acai_all=round(full, 2), acai_one_failed_min=round(min(lost), 3),
                         tw_needed_one_failed=need)
    return out


# ------------------------------------------------------------------ 4 tether
CU_RHO_E, CU_DENS = 1.72e-8, 8960.0


def tether(p_load=1200.0, h=100.0, slack=1.1, loss=0.10, ins_g_per_m=6.0, kevlar_g_per_m=3.0):
    """Two conductors of length L = h x slack. Copper sized for `loss` of the power sent;
    insulation and a Kevlar strength member add a fixed mass per metre (ASSUMED)."""
    L = h * slack
    rows = []
    for v in (48.0, 200.0, 400.0, 800.0):
        i = p_load / v
        r_tot = loss * v * v / p_load                  # P_loss = I^2 R = loss x P
        area = 2 * L * CU_RHO_E / r_tot
        m_cu = CU_DENS * area * 2 * L
        m_all = m_cu + 2 * L * ins_g_per_m / 1000 + L * kevlar_g_per_m / 1000
        awg = -39 * math.log(math.sqrt(4 * area / math.pi) * 1000 / 0.127, 92) + 36
        rows.append(dict(volts=v, amps=round(i, 2), r_ohm=round(r_tot, 3), mm2=round(area * 1e6, 3),
                         awg=round(awg, 1), copper_kg=round(m_cu, 3), tether_kg=round(m_all, 3)))
    return dict(p_load=p_load, length=L, loss=loss, rows=rows)


def main():
    OUT.mkdir(exist_ok=True)
    res = dict(coaxial=coaxial(), tricopter=tricopter(), redundancy=redundancy(),
               tether=tether())
    (OUT / "multi.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
