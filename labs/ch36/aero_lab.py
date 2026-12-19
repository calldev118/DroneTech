"""Lab 36.2: RD-3's aerodynamics by vortex lattice, and the stability it gives.

    tools/venv/bin/python labs/ch36/aero_lab.py            # about a minute

1. The wing alone: lift slope and span efficiency against Chapter 6's lifting line;
   AeroSandbox's VLM on the same wing as an independent check.
2. Planform: rectangular (RD-3), tapered 0.5, rectangular with 3 deg of washout. Where
   does each wing reach its maximum section lift first (tip stall)?
3. The whole aircraft (wing + tail + fin): neutral point, static margin at the CG of
   R36, trim at 16 m/s, elevator power; against Chapter 8's hand estimates.
4. Dihedral 0, 3 and 6 deg: the derivatives that set the lateral modes (Cl_beta,
   Cn_beta, Cl_p, Cn_r, ...), then the roll, spiral and Dutch-roll modes from a linear
   model with RD-3's mass and inertia.
5. Control derivatives (aileron, elevator, rudder) and the coefficients of ArduPilot's
   SITL plane model for RD-3 (results/rd3_sitl.json, flown in Lab 36.5).
Writes results/aero.json and results/aero.npz (Figures 36.5, 36.6 and 36.8).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rd3                                         # noqa: E402
import vlm                                         # noqa: E402

OUT = HERE / "results"
D = math.radians
V = 16.0
CG = (rd3.CG_NOM, 0.0, 0.0)
SM_FUS = rd3.F.RD3_DH_FUS  # neutral-point shift from the fuselage pod (Ch 8): -0.03 c
CL_AIRFOIL_MAX = 1.34     # SD7037 at Re 200,000 to 300,000 (Ch 6)
I_WING = 2.0              # deg, wing rigged to the pod: about the trim angle at 16 m/s


def wing(dihedral=0.0, taper=1.0, washout=0.0, ns=16, nc=8, controls=True):
    """RD-3's wing: same area and span; taper changes the root and tip chords."""
    cr = 2 * rd3.C / (1 + taper)
    ct = cr * taper
    sweep_le = 0.25 * (cr - ct)                       # keep the quarter-chord line straight
    zt = (rd3.B / 2) * math.tan(D(dihedral))
    ctl = [("ail", rd3.AIL_Y[0], rd3.AIL_Y[1], rd3.AIL_HINGE, True)] if controls else []
    return vlm.Surface("wing", [((0, 0, 0), cr, 0.0), ((sweep_le, rd3.B / 2, zt), ct, -washout)],
                       n_span=ns, n_chord=nc, alpha0_deg=math.degrees(rd3.ALPHA0),
                       cm_ac=rd3.CM_AC, controls=ctl)


def tail():
    x = rd3.X_TAIL_AC - 0.25 * rd3.CT
    return vlm.Surface("htail", [((x, 0, rd3.Z_TAIL), rd3.CT, math.degrees(rd3.I_TAIL)),
                                 ((x, rd3.BT / 2, rd3.Z_TAIL), rd3.CT, math.degrees(rd3.I_TAIL))],
                       n_span=6, n_chord=10, controls=[("elev", 0.0, 1.0, rd3.ELEV_HINGE, False)])


def fin():
    x = rd3.X_TAIL_AC - 0.25 * rd3.CV
    return vlm.Surface("fin", [((x, 0, 0.0), rd3.CV, 0.0), ((x, 0, rd3.HV), rd3.CV, 0.0)],
                       n_span=6, n_chord=20, mirror=False, vertical=True,
                       controls=[("rud", 0.0, 1.0, rd3.RUD_HINGE, False)])


def aircraft(dihedral=0.0, **kw):
    return vlm.Aircraft([wing(dihedral, **kw), tail(), fin()], rd3.S, rd3.C, rd3.B, CG)


def slope(ac, key, var, h, **base):
    a = ac.solve(V=V, **{**base, var: base.get(var, 0.0) + h})
    b = ac.solve(V=V, **{**base, var: base.get(var, 0.0) - h})
    return (a[key] - b[key]) / (2 * h)


def part1():
    w = vlm.Aircraft([wing(controls=False, ns=32)], rd3.S, rd3.C, rd3.B, CG)
    cla = slope(w, "CL", "alpha", D(1))
    r = w.solve(alpha=D(4), V=V)
    e = r["CL"] ** 2 / (math.pi * rd3.AR * r["CDi"])
    cl0 = w.solve(alpha=0.0, V=V)["CL"]
    out = dict(cla=round(cla, 3), cl0=round(cl0, 4), e=round(e, 3), ch6_cla=4.74, ch6_e=0.935)
    try:                                            # independent check: AeroSandbox's VLM
        import aerosandbox as asb
        af = asb.Airfoil("naca0001")
        sec = [asb.WingXSec(xyz_le=[0, 0, 0], chord=rd3.C, airfoil=af),
               asb.WingXSec(xyz_le=[0, rd3.B / 2, 0], chord=rd3.C, airfoil=af)]
        ap = asb.Airplane(wings=[asb.Wing(symmetric=True, xsecs=sec)], s_ref=rd3.S,
                          c_ref=rd3.C, b_ref=rd3.B, xyz_ref=list(CG))
        res = []
        for a in (-1.0, 1.0):
            op = asb.OperatingPoint(velocity=V, alpha=a)
            run = asb.VortexLatticeMethod(ap, op, spanwise_resolution=32,
                                          chordwise_resolution=8)
            res.append(run.run())
        out["asb_cla"] = round(float(res[1]["CL"] - res[0]["CL"]) / D(2), 3)
        out["asb_version"] = asb.__version__
    except Exception as exc:                        # noqa: BLE001  (optional tool)
        out["asb_error"] = str(exc)[:80]
    return out


def part2():
    """Section lift coefficient along the span when the wing's CL is 1.0."""
    cases = dict(rectangular=dict(), tapered=dict(taper=0.5), washout=dict(washout=3.0))
    out, curves = {}, {}
    for name, kw in cases.items():
        ac = vlm.Aircraft([wing(controls=False, ns=24, **kw)], rd3.S, rd3.C, rd3.B, CG)
        r0, r1 = ac.solve(alpha=0.0, V=V), ac.solve(alpha=D(5), V=V)
        a = (1.0 - r0["CL"]) / ((r1["CL"] - r0["CL"]) / D(5))
        r = ac.solve(alpha=a, V=V)
        y, c = ac.strip_cl(r, "wing", V)
        right = y > 0
        y, c = y[right], c[right]
        peak = float(y[np.argmax(c)])
        e = r["CL"] ** 2 / (math.pi * rd3.AR * r["CDi"])
        # the wing stalls when its most loaded section reaches the airfoil's maximum
        clmax_wing = CL_AIRFOIL_MAX / float(c.max())
        out[name] = dict(alpha_deg=round(math.degrees(a), 2), cl_max_section=round(float(c.max()), 3),
                         clmax_wing=round(clmax_wing, 3),
                         y_peak=round(peak, 3), cl_tip=round(float(c[-1]), 3),
                         cl_root=round(float(c[0]), 3), e=round(e, 3))
        curves[name] = (y, c)
    return out, curves


def part3():
    ac = aircraft()
    cla = slope(ac, "CL", "alpha", D(1))
    cma = slope(ac, "Cm", "alpha", D(1))
    sm_vlm = -cma / cla
    sm = sm_vlm + SM_FUS
    x_np = rd3.CG_NOM + sm * rd3.C
    cl_trim = rd3.cl(V)
    # trim: solve alpha and elevator for CL = cl_trim and Cm = 0
    r0 = ac.solve(V=V)
    d = D(2)
    re_p = ac.solve(V=V, deflect={"elev": d})
    re_m = ac.solve(V=V, deflect={"elev": -d})
    cm_de = (re_p["Cm"] - re_m["Cm"]) / (2 * d)
    cl_de = (re_p["CL"] - re_m["CL"]) / (2 * d)
    cma_tot = -sm * cla                              # with the fuselage's shift
    A = np.array([[cla, cl_de], [cma_tot, cm_de]])
    rhs = np.array([cl_trim - r0["CL"], -r0["Cm"]])
    a_trim, de_trim = np.linalg.solve(A, rhs)
    # how the trim elevator moves with speed (stick-fixed stability)
    de_v = {}
    for v in (12.5, 16.0, 20.0, 25.0):
        rhs = np.array([rd3.cl(v) - r0["CL"], -r0["Cm"]])
        de_v[v] = round(math.degrees(np.linalg.solve(A, rhs)[1]), 2)
    alphas = np.radians(np.arange(-4, 11, 1.0))
    # Cm about the CG with the fuselage's forward shift of the neutral point (Ch 8)
    cm_curve = [ac.solve(alpha=a, V=V)["Cm"] - SM_FUS * cla * a for a in alphas]
    qh = 2 * V / rd3.C                              # q for q c / 2V = 1
    cmq = slope(ac, "Cm", "q", 0.02 * qh) * qh
    return dict(cla=round(cla, 3), cma_vlm=round(cma, 4), sm_vlm=round(sm_vlm, 4),
                sm=round(sm, 4), x_np_mm=round(x_np * 1000, 1), ch8_np_mm=101.0,
                cm0=round(r0["Cm"], 4), cl0=round(r0["CL"], 4), cm_de=round(cm_de, 4),
                cm_q=round(cmq, 3),
                cl_de=round(cl_de, 4), cl_trim=round(cl_trim, 4),
                alpha_trim_deg=round(math.degrees(a_trim), 2),
                elev_trim_deg=round(math.degrees(de_trim), 2), elev_vs_speed=de_v), \
        (np.degrees(alphas), np.array(cm_curve))


def lateral(dihedral):
    ac = aircraft(dihedral)
    a0 = D(2.0)
    base = dict(alpha=a0)
    h = D(1)
    pb = 2 * V / rd3.B                               # p for p b / 2V = 1
    der = {}
    for k in ("CY", "Cl", "Cn"):
        der[k + "_b"] = slope(ac, k, "beta", h, **base)
        der[k + "_p"] = slope(ac, k, "p", 0.02 * pb, **base) * pb
        der[k + "_r"] = slope(ac, k, "r", 0.02 * pb, **base) * pb
    ix, iy, iz = rd3.inertia()
    m = rd3.mass()
    qS = 0.5 * vlm.RHO * V * V * rd3.S
    b = rd3.B
    # dimensional derivatives (body axes, small alpha), state x = [v, p, r, phi]
    Yv, Yp, Yr = qS * der["CY_b"] / V, qS * b * der["CY_p"] / (2 * V), qS * b * der["CY_r"] / (2 * V)
    Lv, Lp, Lr = qS * b * der["Cl_b"] / V, qS * b * b * der["Cl_p"] / (2 * V), qS * b * b * der["Cl_r"] / (2 * V)
    Nv, Np_, Nr = qS * b * der["Cn_b"] / V, qS * b * b * der["Cn_p"] / (2 * V), qS * b * b * der["Cn_r"] / (2 * V)
    A = np.array([[Yv / m, Yp / m, Yr / m - V, rd3.G],
                  [Lv / ix, Lp / ix, Lr / ix, 0.0],
                  [Nv / iz, Np_ / iz, Nr / iz, 0.0],
                  [0.0, 1.0, 0.0, 0.0]])
    ev = np.linalg.eigvals(A)
    real = sorted([e.real for e in ev if abs(e.imag) < 1e-6])
    cplx = [e for e in ev if e.imag > 1e-6]
    roll = min(real)                                   # fast, strongly negative
    spiral = max(real)
    dr = cplx[0] if cplx else complex(float("nan"), 0)
    wn = abs(dr)
    out = {k: round(v, 4) for k, v in der.items()}
    out.update(roll_tau_s=round(-1 / roll, 3),
               spiral_root=round(spiral, 4),
               spiral_time=round((math.log(2) / spiral) if spiral > 0 else (-1 / spiral), 1),
               spiral_stable=bool(spiral < 0),
               dutch_period_s=round(2 * math.pi / dr.imag, 2) if cplx else None,
               dutch_zeta=round(-dr.real / wn, 3) if cplx else None,
               criterion=round(der["Cl_b"] * der["Cn_r"] - der["Cl_r"] * der["Cn_b"], 5))
    return out


def part5():
    ac = aircraft(3.0)
    d = D(5)
    res = {}
    for name in ("ail", "elev", "rud"):
        rp = ac.solve(alpha=D(2), V=V, deflect={name: d})
        rm = ac.solve(alpha=D(2), V=V, deflect={name: -d})
        res[name] = {k: round((rp[k] - rm[k]) / (2 * d), 4) for k in ("CL", "CY", "Cl", "Cm", "Cn")}
    return res


def sitl_model(p3, lat, ctl, mass_model=2.0):
    """Coefficients for ArduPilot's SITL plane model (SIM_Plane.cpp, 4.7.3).

    That model has a fixed mass of 2 kg, uses the moments it computes directly as
    angular accelerations (no inertia), and scales them with its own s, b and c. So we
    keep RD-3's wing loading and aspect ratio by shrinking s, b and c in proportion to
    2 kg / RD-3's mass, and multiply every moment coefficient so that the angular
    accelerations equal RD-3's (moment / inertia). Rate terms use b' and c', so they get
    one more factor b / b' or c / c'.

    The wing is rigged at I_WING to the pod, the cruise angle of attack, so that the pod
    and its camera fly level at 16 m/s; SITL's body axis is the pod's, so the lift and
    moment at zero body angle, and the stall angle, move by I_WING."""
    m = rd3.mass()
    iw = math.radians(I_WING)
    ix, iy, iz = rd3.inertia()
    k = mass_model / m
    s2, b2, c2 = rd3.S * k, rd3.B * math.sqrt(k), rd3.C * math.sqrt(k)
    kl = rd3.S * rd3.B / (ix * s2 * b2)
    km = rd3.S * rd3.C / (iy * s2 * c2)
    kn = rd3.S * rd3.B / (iz * s2 * b2)
    eff = rd3.FLAP_EFF                  # every control derivative scaled as in Lab 36.3
    ta, te, tr = (math.radians(rd3.THROWS[k]) * eff for k in ("ail", "elev", "rud"))
    j = dict(s=round(s2, 4), b=round(b2, 4), c=round(c2, 4),
             c_lift_0=round(p3["cl0"] + p3["cla"] * iw, 4), c_lift_a=round(p3["cla"], 3),
             c_lift_q=0.0,
             c_lift_deltae=round(-abs(p3["cl_de"]) * te, 4), mcoeff=50.0, oswald=rd3.E_OSW,
             alpha_stall=round((rd3.CLMAX - p3["cl0"]) / p3["cla"] - iw, 4),
             c_drag_q=0.0, c_drag_deltae=0.0, c_drag_p=rd3.CD0,
             c_y_0=0.0, c_y_b=round(lat["CY_b"], 4), c_y_p=0.0, c_y_r=0.0, c_y_deltaa=0.0,
             c_y_deltar=round(-abs(ctl["rud"]["CY"]) * tr, 4),
             c_l_0=0.0, c_l_p=round(lat["Cl_p"] * kl * rd3.B / b2, 3),
             c_l_b=round(lat["Cl_b"] * kl, 4), c_l_r=round(lat["Cl_r"] * kl * rd3.B / b2, 3),
             c_l_deltaa=round(abs(ctl["ail"]["Cl"]) * ta * kl, 4),
             c_l_deltar=round(-abs(ctl["rud"]["Cl"]) * tr * kl, 4),
             c_m_0=round((p3["cm0"] - p3["sm"] * p3["cla"] * iw) * km, 4),
             c_m_a=round(-p3["sm"] * p3["cla"] * km, 4),
             c_m_q=round(p3["cm_q"] * km * rd3.C / c2, 2),
             c_m_deltae=round(abs(ctl["elev"]["Cm"]) * te * km, 4),
             c_n_0=0.0, c_n_b=round(lat["Cn_b"] * kn, 4), c_n_p=round(lat["Cn_p"] * kn * rd3.B / b2, 4),
             c_n_r=round(lat["Cn_r"] * kn * rd3.B / b2, 3),
             c_n_deltaa=round(-abs(ctl["ail"]["Cn"]) * ta * kn, 5),
             c_n_deltar=round(abs(ctl["rud"]["Cn"]) * tr * kn, 4),
             deltaa_max=round(ta / eff, 4), deltae_max=round(te / eff, 4),
             deltar_max=round(tr / eff, 4), CGOffset=[0.0, 0.0, 0.0])
    return j, dict(k=round(k, 4), kl=round(kl, 3), km=round(km, 3), kn=round(kn, 3))


def main():
    OUT.mkdir(exist_ok=True)
    p1 = part1()
    print("1 wing alone:", p1)
    p2, curves = part2()
    print("2 planforms at CL 1.0:", p2)
    p3, (al, cmc) = part3()
    print("3 whole aircraft:", p3)
    lat = {g: lateral(g) for g in (0.0, 3.0, 6.0)}
    for g, v in lat.items():
        print(f"4 dihedral {g}:", v)
    ctl = part5()
    print("5 controls (per rad):", ctl)
    j, scale = sitl_model(p3, lat[3.0], ctl)
    (OUT / "rd3_sitl.json").write_text(json.dumps(j, indent=1))
    print("  SITL model scale factors:", scale)
    ix, iy, iz = rd3.inertia()
    res = dict(mass=round(rd3.mass(), 3), inertia=[round(ix, 4), round(iy, 4), round(iz, 4)],
               part1=p1, part2=p2, part3=p3, lateral={str(k): v for k, v in lat.items()},
               controls=ctl, sitl_scale=scale)
    (OUT / "aero.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "aero.npz", **{f"y_{k}": v[0] for k, v in curves.items()},
                        **{f"cl_{k}": v[1] for k, v in curves.items()}, alpha=al, cm=cmc)
    ac = aircraft(3.0)
    np.savez_compressed(OUT / "aero_panels.npz", P1=ac.P1, P2=ac.P2, CP=ac.CP,
                        gam=ac.solve(alpha=D(p3["alpha_trim_deg"]), V=V,
                                     deflect={"elev": D(p3["elev_trim_deg"])})["gamma"],
                        surf=np.array([q["surf"] for q in ac.p]))
    print("wrote results/aero.json, aero.npz, rd3_sitl.json")


if __name__ == "__main__":
    main()
