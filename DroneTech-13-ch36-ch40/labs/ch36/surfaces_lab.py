"""Lab 36.3: RD-3's control surfaces: roll rate, elevator authority, rudder, hinge moments
and servos.

    tools/venv/bin/python labs/ch36/surfaces_lab.py          # about half a minute

1. Ailerons (25 % chord, 50 to 95 % of the half-span): steady roll rate p b / 2V and
   time to 30 deg of bank at 1.3 V_s and at cruise, for throws of 10, 15 and 20 deg.
2. Elevator (30 % of the tail chord): the deflection that holds every speed from the
   stall to 22 m/s at the forward and aft CG limits of R36; tail lift coefficient.
3. Rudder (35 % of the fin chord): the steady sideslip full rudder holds.
4. Hinge moments from the vortex lattice itself (pressure on the panels behind each
   hinge), then the servo torque through the linkage at V_D = 27.5 m/s, with margin.
The vortex lattice is inviscid. Chapter 8 took tau = 0.5 for a 30 % elevator where thin-
airfoil theory gives 0.66; every control derivative here is scaled by the same 0.76.
Writes results/surfaces.json (Figures 36.7 and 36.8).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import aero_lab as A                               # noqa: E402
import rd3                                         # noqa: E402
import vlm                                         # noqa: E402

OUT = HERE / "results"
D = math.radians
EFF = rd3.FLAP_EFF        # real/ideal flap effectiveness (Ch 8's tau against thin-airfoil)
V_D = 27.5                # design dive speed (Ch 8)
LINK = 12.0 / 16.0        # servo arm 12 mm, control horn 16 mm (ASSUMED)
SERVOS = [("9 g analogue", 1.6, 9), ("17 g digital", 3.5, 17), ("25 g metal gear", 6.0, 25)]
# (class, kg cm at 5 V, grams): typical catalogue values of each class (ASSUMED)


def aircraft(nc_wing=16):
    w = A.wing(3.0, nc=nc_wing)
    return vlm.Aircraft([w, A.tail(), A.fin()], rd3.S, rd3.C, rd3.B, A.CG)


def ailerons(aero):
    cl_da = abs(aero["controls"]["ail"]["Cl"]) * EFF
    cl_p = aero["lateral"]["3.0"]["Cl_p"]
    out = {}
    for v in (12.0, 16.0):
        for th in (10, 15, 20):
            pb2v = cl_da * D(th) / -cl_p
            p = pb2v * 2 * v / rd3.B
            tau = aero["lateral"]["3.0"]["roll_tau_s"]
            t30 = D(30) / p + tau + 0.05          # plus the servo's 0.05 s (ASSUMED)
            out[f"{v:.0f} m/s, {th} deg"] = dict(pb2v=round(pb2v, 3), p_deg_s=round(math.degrees(p)),
                                                 t30_s=round(t30, 2))
    return out


def elevator(aero):
    p3 = aero["part3"]
    cla, cl0, cm0 = p3["cla"], p3["cl0"], p3["cm0"]
    cm_de, cl_de = p3["cm_de"] * EFF, p3["cl_de"] * EFF
    res = {}
    for name, x in (("forward 64 mm", rd3.CG_FWD), ("nominal 76 mm", rd3.CG_NOM),
                    ("aft 89 mm", rd3.CG_AFT)):
        sm = p3["sm"] + (rd3.CG_NOM - x) / rd3.C
        # Cm about the new CG: Cm0 also moves with the lift's arm (x - x_nominal) / c
        cm0_x = cm0 + cl0 * (x - rd3.CG_NOM) / rd3.C
        cma = -sm * cla
        A_ = np.array([[cla, cl_de], [cma, cm_de]])
        row = {}
        for v in (rd3.v_stall(), 1.3 * rd3.v_stall(), 16.0, 22.0):
            cl_need = rd3.cl(v)
            a, de = np.linalg.solve(A_, [cl_need - cl0, -cm0_x])
            row[f"{v:.1f}"] = round(math.degrees(de), 1)
        res[name] = dict(sm=round(sm, 3), elev_deg=row)
    return res


def rudder(aero):
    lat = aero["lateral"]["3.0"]
    cn_dr = abs(aero["controls"]["rud"]["Cn"]) * EFF
    beta = cn_dr * D(rd3.THROWS["rud"]) / lat["Cn_b"]
    return dict(beta_full_rudder_deg=round(math.degrees(beta), 1),
                crosswind_at_12=round(12 * math.sin(beta), 1))


def hinge_moments(ac):
    """Hinge moment coefficients C_h = H / (q S_f c_f) from the lattice's panel forces."""
    surfs = {"ail": ("wing", rd3.AIL_HINGE * rd3.C, rd3.C * (1 - rd3.AIL_HINGE)),
             "elev": ("htail", rd3.X_TAIL_AC - 0.25 * rd3.CT + rd3.ELEV_HINGE * rd3.CT,
                      rd3.CT * (1 - rd3.ELEV_HINGE))}
    out = {}
    for name, (surf, xh, cf) in surfs.items():
        idx = [i for i, q in enumerate(ac.p) if q["surf"] == surf and q["ctl"]
               and ac.MID[i, 1] > 0]                  # right-hand flap only
        strips = {round(float(ac.MID[i, 1]), 6): ac.DS[i] for i in idx}
        area = sum(strips.values()) * cf              # flap span x flap chord

        def H(**kw):
            r = ac.solve(V=1.0, **kw)
            f_up = r["F"][idx, 2]
            arm = ac.MID[idx, 0] - xh                 # behind the hinge: lift there pulls TE up
            return float(-(f_up * arm).sum()) / (0.5 * vlm.RHO * area * cf)
        a = D(2)
        ch_a = (H(alpha=a) - H(alpha=-a)) / (2 * a)
        d = {name: D(5)}
        dm = {name: -D(5)}
        ch_d = (H(deflect=d) - H(deflect=dm)) / (2 * D(5))
        out[name] = dict(ch_alpha=round(ch_a, 3), ch_delta=round(ch_d, 3), area_m2=round(area, 4),
                         chord_m=round(cf, 4))
    return out


def servo(h):
    q = 0.5 * 1.225 * V_D ** 2
    res = {}
    for name, c in h.items():
        # worst case: full throw against the air, with 4 deg of extra local angle (gust)
        th = rd3.THROWS[name]
        ch = abs(c["ch_delta"]) * D(th) + abs(c["ch_alpha"]) * D(4)
        hm = q * c["area_m2"] * c["chord_m"] * ch * EFF      # N m at the hinge
        t_servo = hm * LINK                                   # N m at the servo
        need = 2.0 * t_servo / 0.0980665                      # kg cm, 2 x margin
        pick = next((s for s in SERVOS if s[1] >= need), SERVOS[-1])
        res[name] = dict(hinge_Nm=round(hm, 3), servo_kgcm=round(t_servo / 0.0980665, 2),
                         need_kgcm=round(need, 2), servo=pick[0],
                         throw_deg=th, servo_throw_deg=round(th / LINK, 1))
    return res


def main():
    aero = json.loads((OUT / "aero.json").read_text())
    ail = ailerons(aero)
    print("1 ailerons:", ail)
    el = elevator(aero)
    print("2 elevator (deg, + = trailing edge down):", el)
    ru = rudder(aero)
    print("3 rudder:", ru)
    h = hinge_moments(aircraft())
    print("4 hinge moment coefficients (per rad, inviscid):", h)
    sv = servo(h)
    print("  servos at V_D 27.5 m/s:", sv)
    (OUT / "surfaces.json").write_text(json.dumps(dict(ailerons=ail, elevator=el, rudder=ru,
                                                       hinge=h, servos=sv, eff=round(EFF, 3)),
                                                  indent=1))
    print("wrote results/surfaces.json")


if __name__ == "__main__":
    main()
