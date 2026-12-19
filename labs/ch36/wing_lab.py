"""Lab 36.4: a reflexed airfoil of our own and a flying-wing RD-3.

    tools/venv/bin/python labs/ch36/wing_lab.py            # about a minute (XFOIL)

1. Thin-airfoil theory designs a camber line z = h x (1 - x)(1 - k x): k is chosen so
   that the moment about the quarter chord is zero (a reflexed line: the rear rises
   again). A 10 % NACA thickness is wrapped round it, and XFOIL then corrects k until
   the real (viscous) moment at Cl 0.4 is zero too: the airfoil "RD3-R10".
2. XFOIL at Re 200,000: RD3-R10 against RD-3's SD7037 (Cm, drag, L/D, Clmax).
3. RD-3W, a flying-wing RD-3 with the same span and area: taper 0.5, 25 deg of
   leading-edge sweep, elevons on the outer wing. With each airfoil and with 0 or 3 deg
   of washout: neutral point, the CG for an 8 % static margin, the elevon deflection
   and angle of attack that trim at RD-3's cruise CL, and the span efficiency at trim.
4. Pitch damping: the short-period mode of RD-3 (tail) and RD-3W (no tail).
Writes results/wing.json, results/wing.npz and results/rd3r10.dat (Figure 36.9).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "labs" / "ch06" / "xfoil"))
import rd3                                          # noqa: E402
import vlm                                          # noqa: E402
from xfoilrun import AIRFOILS, polar, read_dat     # noqa: E402

OUT = HERE / "results"
D = math.radians
RE = 200_000
CL_CRUISE = rd3.cl(16.0)                            # 0.399
SM_FW = 0.08                                        # flying-wing static margin (ASSUMED)


# ------------------------------------------------------------------ 1 camber line
def thin_airfoil(zfun, n=4000):
    """alpha_L0 (rad) and Cm about c/4 of a camber line z(x), by Glauert's integrals."""
    th = np.linspace(0, math.pi, n)
    x = 0.5 * (1 - np.cos(th))
    dz = np.gradient(zfun(x), x, edge_order=2)
    a1 = 2 / math.pi * np.trapezoid(dz * np.cos(th), th)
    a2 = 2 / math.pi * np.trapezoid(dz * np.cos(2 * th), th)
    a0l = -1 / math.pi * np.trapezoid(dz * (np.cos(th) - 1), th)
    return a0l, math.pi / 4 * (a2 - a1)


def camber(h, k):
    return lambda x: h * x * (1 - x) * (1 - k * x)


def design_k(h, cm_target=0.0):
    lo, hi = 0.0, 3.0
    for _ in range(60):                             # bisection: Cm rises with k
        k = 0.5 * (lo + hi)
        if thin_airfoil(camber(h, k))[1] < cm_target:
            lo = k
        else:
            hi = k
    return k


H_CAMBER = 0.12                                    # camber line's size factor


def cm_xfoil(k, path):
    """XFOIL's Cm at Cl 0.4 for the airfoil with this k (written to path)."""
    xy = make_airfoil(H_CAMBER, k)
    path.write_text("RD3-R10\n" + "".join(f"{x:.6f} {y:.6f}\n" for x, y in xy))
    p = polar(str(path), RE, alphas=(-1.0, 5.0, 1.0))
    return float(np.interp(0.4, p["CL"], p["CM"])), xy


def design_xfoil(k0, path, steps=10):
    lo, hi = k0, k0 + 2.0                           # Cm rises with k
    for _ in range(steps):
        k = 0.5 * (lo + hi)
        cm, _ = cm_xfoil(k, path)
        lo, hi = (k, hi) if cm < 0 else (lo, k)
    return 0.5 * (lo + hi)


def make_airfoil(h, k, t=0.10, n=81):
    beta = np.linspace(0, math.pi, n)
    x = 0.5 * (1 - np.cos(beta))
    yt = 5 * t * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3
                  - 0.1036 * x ** 4)
    zc = camber(h, k)(x)
    up = np.c_[x[::-1], (zc + yt)[::-1]]
    lo = np.c_[x[1:], (zc - yt)[1:]]
    return np.vstack([up, lo])


# ------------------------------------------------------------------ 3 flying wing
CR, CT_, SWEEP = 0.3333, 0.1667, 25.0               # root, tip chord (m); LE sweep (deg)
ELEVON = (0.55, 0.95, 0.75)                         # outer 40 % of the half-span, 25 % chord


def mac():
    lam = CT_ / CR
    c = 2 / 3 * CR * (1 + lam + lam * lam) / (1 + lam)
    y = rd3.B / 6 * (1 + 2 * lam) / (1 + lam)
    return c, y * math.tan(D(SWEEP))                # MAC and its leading edge's x


def flying_wing(a0_deg, cm_ac, washout):
    xt = (rd3.B / 2) * math.tan(D(SWEEP))
    s = vlm.Surface("wing", [((0, 0, 0), CR, 0.0), ((xt, rd3.B / 2, 0), CT_, -washout)],
                    n_span=20, n_chord=8, alpha0_deg=a0_deg, cm_ac=cm_ac,
                    controls=[("elevon", ELEVON[0], ELEVON[1], ELEVON[2], False)])
    c, xle = mac()
    return vlm.Aircraft([s], rd3.S, c, rd3.B, (xle + 0.25 * c, 0, 0))


def fw_case(a0_deg, cm_ac, washout):
    ac = flying_wing(a0_deg, cm_ac, washout)
    c, xle = mac()
    h = D(1)
    r_p, r_m = ac.solve(alpha=h), ac.solve(alpha=-h)
    cla = (r_p["CL"] - r_m["CL"]) / (2 * h)
    cma = (r_p["Cm"] - r_m["Cm"]) / (2 * h)
    x_np = ac.xref[0] - cma / cla * c               # about the MAC quarter chord
    x_cg = x_np - SM_FW * c
    cg = (x_cg, 0, 0)
    r0 = ac.solve(cg=cg)
    d = D(2)
    e_p, e_m = ac.solve(deflect={"elevon": d}, cg=cg), ac.solve(deflect={"elevon": -d}, cg=cg)
    cl_d, cm_d = (e_p["CL"] - e_m["CL"]) / (2 * d), (e_p["Cm"] - e_m["Cm"]) / (2 * d)
    cma_cg = -SM_FW * cla
    a, de = np.linalg.solve([[cla, cl_d], [cma_cg, cm_d]], [CL_CRUISE - r0["CL"], -r0["Cm"]])
    rt = ac.solve(alpha=a, deflect={"elevon": de}, cg=cg)
    e = rt["CL"] ** 2 / (math.pi * rd3.AR * rt["CDi"])
    qh = 2 * 16.0 / c
    cmq = (ac.solve(q=0.02 * qh, V=16.0, cg=cg)["Cm"]
           - ac.solve(q=-0.02 * qh, V=16.0, cg=cg)["Cm"]) / 0.04
    y, clv = ac.strip_cl(rt, "wing")
    keep = y > 0
    return dict(cla=round(cla, 3), x_np_mm=round(x_np * 1000, 1), x_cg_mm=round(x_cg * 1000, 1),
                mac_m=round(c, 4), cm0_cg=round(r0["Cm"], 4), alpha_deg=round(math.degrees(a), 2),
                elevon_deg=round(math.degrees(de), 2), e=round(e, 3), cdi=round(rt["CDi"], 5),
                cm_q=round(cmq, 3)), (y[keep], clv[keep])


# ------------------------------------------------------------------ 4 short period
def short_period(cla, cma, cmq, iyy, c, m, cmad=0.0, v=16.0):
    """Two-state short-period model (alpha, q). cmad: the tail's downwash-lag term."""
    q = 0.5 * 1.225 * v * v
    za = -q * rd3.S * cla / m                       # m/s^2 per rad
    ma = q * rd3.S * c * cma / iyy
    mq = q * rd3.S * c * cmq * (c / (2 * v)) / iyy
    mad = q * rd3.S * c * cmad * (c / (2 * v)) / iyy
    a = np.array([[za / v, 1.0], [ma + mad * za / v, mq + mad]])
    ev = np.linalg.eigvals(a)
    lam = ev[np.argmax(ev.imag)]
    wn = abs(lam)
    if abs(lam.imag) < 1e-9:
        return dict(roots=[round(float(x.real), 2) for x in ev], period_s=None, zeta=None)
    return dict(period_s=round(2 * math.pi / lam.imag, 2), zeta=round(-lam.real / wn, 3),
                wn=round(wn, 2))


def iyy_flying_wing(x_cg):
    """Wing 0.60 kg spread along its quarter-chord line; the other 2.29 kg (pod, battery,
    camera, motor) within +-0.15 m of the CG (ASSUMED layout)."""
    y = np.linspace(-1, 1, 201) * rd3.B / 2
    x = 0.25 * (CR + (CT_ - CR) * np.abs(y) / (rd3.B / 2)) + np.abs(y) * math.tan(D(SWEEP))
    iw = 0.60 * np.mean((x - x_cg) ** 2)
    return iw + 2.29 * 0.15 ** 2 / 3


def main():
    OUT.mkdir(exist_ok=True)
    k_thin = design_k(H_CAMBER)
    dat = OUT / "rd3r10.dat"
    cm_thin, _ = cm_xfoil(k_thin, dat)
    k = design_xfoil(k_thin, dat)
    cm_k, xy = cm_xfoil(k, dat)
    print(f"1 thin-airfoil k {k_thin:.4f} gives XFOIL Cm {cm_thin:.4f}; "
          f"XFOIL-corrected k {k:.4f} gives {cm_k:.4f}")
    a0, cm = thin_airfoil(camber(H_CAMBER, k))
    zc = camber(H_CAMBER, k)
    xs = np.linspace(0, 1, 2001)
    print(f"  camber line h {H_CAMBER}, k {k:.4f}: max camber {zc(xs).max() * 100:.2f} % at "
          f"x {xs[np.argmax(zc(xs))]:.3f}, reflex {zc(xs).min() * 100:.2f} %; "
          f"thin-airfoil alpha_L0 {math.degrees(a0):.2f} deg, Cm {cm:.4f}")
    a0p, cmp_ = thin_airfoil(camber(H_CAMBER, 0.0))
    print(f"   same h without reflex (k 0): alpha_L0 {math.degrees(a0p):.2f}, Cm {cmp_:.4f}")
    pol = {}
    for name, af in (("RD3-R10", str(dat)), ("SD7037", str(AIRFOILS / "sd7037.dat"))):
        p = polar(af, RE, alphas=(-4.0, 12.0, 0.5))
        al, cl_, cd_, cm_ = (np.array(p[c]) for c in ("alpha", "CL", "CD", "CM"))
        i = np.argsort(cl_[: np.argmax(cl_) + 1])
        at = lambda arr, c: float(np.interp(c, cl_[: np.argmax(cl_) + 1][i], arr[: np.argmax(cl_) + 1][i]))
        pol[name] = dict(alpha=al, CL=cl_, CD=cd_, CM=cm_)
        a_l0 = at(al, 0.0)
        print(f"2 {name}: alpha_L0 {a_l0:.2f} deg; at Cl 0.4: Cd {at(cd_, 0.4):.4f}, "
              f"Cm {at(cm_, 0.4):.4f}, L/D {0.4 / at(cd_, 0.4):.1f}; Clmax {cl_.max():.3f}; "
              f"best L/D {(cl_ / cd_).max():.1f}")
        pol[name]["summary"] = dict(alpha_l0=round(a_l0, 2), cd_04=round(at(cd_, 0.4), 5),
                                    cm_04=round(at(cm_, 0.4), 4), ld_04=round(0.4 / at(cd_, 0.4), 1),
                                    clmax=round(float(cl_.max()), 3),
                                    ld_max=round(float((cl_ / cd_).max()), 1))
    cases, spans = {}, {}
    for name in ("SD7037", "RD3-R10"):
        s = pol[name]["summary"]
        for wo in (0.0, 3.0):
            res, curve = fw_case(s["alpha_l0"], s["cm_04"], wo)
            key = f"{name}, washout {wo:.0f}"
            cases[key] = res
            spans[key] = curve
            print(f"3 RD-3W {key}: {res}")
    c, _ = mac()
    m = rd3.mass()
    rd3w = cases["RD3-R10, washout 3"]
    iyy_w = iyy_flying_wing(rd3w["x_cg_mm"] / 1000)
    aero = json.loads((OUT / "aero.json").read_text())["part3"]
    F = rd3.F
    cmad = -2 * F.RD3_ETA_T * F.RD3_A_T * F.RD3_VH * F.RD3_LT / rd3.C * F.RD3_DEDA
    sp_t = short_period(aero["cla"], -aero["sm"] * aero["cla"], aero["cm_q"], rd3.inertia()[1],
                        rd3.C, m, cmad=cmad)
    sp_w = short_period(rd3w["cla"], -SM_FW * rd3w["cla"], rd3w["cm_q"], iyy_w, c, m - 0.30)
    print(f"4 short period: RD-3 {sp_t} (Ch 8: 1.34 s, 0.85); RD-3W (Iyy {iyy_w:.3f}) {sp_w}")
    res = dict(k=round(k, 4), k_thin=round(k_thin, 4), cm_thin_xfoil=round(cm_thin, 4),
               cm_design_xfoil=round(cm_k, 4), h=H_CAMBER, cmad=round(cmad, 3), thin=dict(alpha_l0=round(math.degrees(a0), 2), cm=round(cm, 4),
                                        alpha_l0_k0=round(math.degrees(a0p), 2), cm_k0=round(cmp_, 4)),
               max_camber=round(float(zc(xs).max()), 4), reflex=round(float(zc(xs).min()), 4),
               polars={n: p["summary"] for n, p in pol.items()}, flying_wing=cases,
               mac=round(c, 4), iyy_w=round(iyy_w, 4), short_period=dict(rd3=sp_t, rd3w=sp_w))
    (OUT / "wing.json").write_text(json.dumps(res, indent=1))
    sd = read_dat(AIRFOILS / "sd7037.dat")
    np.savez_compressed(OUT / "wing.npz", r10=xy, sd=np.array(sd[1]),
                        **{f"{n}_{c_}": pol[n][c_] for n in pol for c_ in ("alpha", "CL", "CD", "CM")},
                        **{f"span_{i}_y": v[0] for i, v in enumerate(spans.values())},
                        **{f"span_{i}_cl": v[1] for i, v in enumerate(spans.values())},
                        span_names=np.array(list(spans)))
    print("wrote results/wing.json, wing.npz, rd3r10.dat")


if __name__ == "__main__":
    main()
