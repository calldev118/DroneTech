"""Blade element momentum theory (BEMT) for a propeller in hover or axial flight.

The blade is cut into rings (annuli). For each ring two descriptions of the
same thrust and torque must agree:

  blade element:  dT = 1/2 rho W^2 B c (Cl cos(phi) - Cd sin(phi)) dr
                  dQ = 1/2 rho W^2 B c (Cl sin(phi) + Cd cos(phi)) r dr
  momentum:       dT = 4 pi r rho u v F dr        (v = axial induced speed)
                  dQ = 4 pi r^2 rho u w F dr      (w = swirl at the disk)

with u = V + v the axial speed through the disk, Omega r - w the tangential
speed, W the resultant, phi the inflow angle and F Prandtl's tip-loss factor.

For each ring the program finds the inflow angle phi that satisfies both
(a one-variable root, solved by bisection), then adds up the rings.

    from bemt import Rotor
    rot = Rotor()                       # RD-2's APC 10 x 4.7, E63 sections
    res = rot.solve(rpm=4983, v=0.0)    # hover
    print(res["T"], res["P"], res["CT"], res["CP"])

Run:  python3 bemt/bemt.py   (from labs/ch07) for RD-2's hover point and a
comparison with the UIUC measurements.
Worked examples 7.4 and 7.5 (Section 7.3) and Lab 7.1.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import rotor  # noqa: E402
from polars import Section  # noqa: E402


class Rotor:
    def __init__(self, prop=rotor.PROP, blades=2, n_rings=40, hub=0.15, tip_loss=True,
                 section=None, dbeta=0.0, cd_factor=1.0):
        rR, cR, beta = rotor.geometry(prop)
        self.D = rotor.diameter(prop)
        self.R = self.D / 2
        self.B = blades
        self.hub = hub
        self.tip_loss = tip_loss
        self.sec = section or Section()
        # ring mid-points from the hub to the tip (cosine spacing: finer near the tip)
        edges = hub + (1 - hub) * 0.5 * (1 - np.cos(np.linspace(0, math.pi, n_rings + 1)))
        self.x = 0.5 * (edges[1:] + edges[:-1])
        self.dx = np.diff(edges)
        self.c = np.interp(self.x, rR, cR) * self.R
        self.beta = np.radians(np.interp(self.x, rR, beta) + dbeta)
        self.cd_factor = cd_factor          # calibration: drag the model misses

    def _ring(self, r, c, beta, omega, v_inf, rho, nu):
        """Solve one ring. Returns a dict of local values."""
        B, R = self.B, self.R
        sigma = B * c / (2 * math.pi * r)

        def state(phi):
            s, co = math.sin(phi), math.cos(phi)
            F = 1.0
            if self.tip_loss:
                f = B * (R - r) / (2 * r * abs(s))
                F = 2 / math.pi * math.acos(min(1.0, math.exp(-f)))
                F = max(F, 1e-4)
            # first guess of W for the Reynolds number: blade speed
            w_guess = math.hypot(omega * r, v_inf)
            a_deg = math.degrees(beta - phi)
            cl, cd = self.sec.coeffs(a_deg, w_guess * c / nu)
            cd *= self.cd_factor
            cn, ct = cl * co - cd * s, cl * s + cd * co
            kt = sigma * ct / (4 * F * s * co)      # swirl factor
            ut = omega * r / (1 + kt)               # tangential speed at the disk
            u = ut * math.tan(phi)                  # axial speed at the disk
            k = sigma * cn / (4 * F * s * s)
            return dict(F=F, cl=cl, cd=cd, cn=cn, ct=ct, u=u, ut=ut, k=k,
                        alpha=a_deg, resid=u * (1 - k) - v_inf)

        lo, hi = math.radians(0.05), math.radians(89.0)
        f_lo = state(lo)["resid"]
        # scan for the first sign change from small phi, then bisect
        prev, prev_f = lo, f_lo
        for phi in np.linspace(lo, hi, 300)[1:]:
            f = state(phi)["resid"]
            if (f > 0) != (prev_f > 0):
                a, b = prev, phi
                for _ in range(60):
                    m = 0.5 * (a + b)
                    if (state(m)["resid"] > 0) == (prev_f > 0):
                        a = m
                    else:
                        b = m
                phi = 0.5 * (a + b)
                st = state(phi)
                W = math.hypot(st["u"], st["ut"])
                st.update(phi=phi, W=W, Re=W * c / nu, sigma=sigma,
                          dT=0.5 * rho * W ** 2 * B * c * st["cn"],
                          dQ=0.5 * rho * W ** 2 * B * c * st["ct"] * r)
                return st
            prev, prev_f = phi, f
        raise RuntimeError("no inflow solution at r = %.3f" % r)

    def solve(self, rpm, v=0.0, rho=rotor.RHO0, nu=rotor.NU0):
        omega = rpm * 2 * math.pi / 60
        rings = [self._ring(x * self.R, c, b, omega, v, rho, nu)
                 for x, c, b in zip(self.x, self.c, self.beta)]
        dr = self.dx * self.R
        dT = np.array([g["dT"] for g in rings])
        dQ = np.array([g["dQ"] for g in rings])
        T, Q = float(np.sum(dT * dr)), float(np.sum(dQ * dr))
        P = Q * omega
        n = rpm / 60
        CT, CP = T / (rho * n ** 2 * self.D ** 4), P / (rho * n ** 3 * self.D ** 5)
        J = v / (n * self.D)
        out = dict(rpm=rpm, v=v, T=T, Q=Q, P=P, CT=CT, CP=CP, J=J,
                   eta=(T * v / P) if v > 0 else 0.0,
                   x=self.x, dT=dT, dQ=dQ, rings=rings)
        if v == 0:
            out["FM"] = rotor.figure_of_merit(CT, CP)
        return out


def calibrate(prop=rotor.PROP, rpm=5000, section=None):
    """Find the blade-angle offset and drag factor that make BEMT match the measured
    static CT and CP at one rpm (two numbers from one thrust-stand point)."""
    sec = section or Section()
    r_m, ct_m, cp_m = rotor.static(prop)
    ctm, cpm = np.interp(rpm, r_m, ct_m), np.interp(rpm, r_m, cp_m)
    db, cf = 0.0, 1.0
    for _ in range(3):                      # CT mainly sets dbeta, CP mainly sets cf
        lo, hi = -2.0, 5.0
        for _ in range(25):
            m = 0.5 * (lo + hi)
            if Rotor(prop, section=sec, dbeta=m, cd_factor=cf).solve(rpm)["CT"] < ctm:
                lo = m
            else:
                hi = m
        db = 0.5 * (lo + hi)
        lo, hi = 0.5, 3.0
        for _ in range(25):
            m = 0.5 * (lo + hi)
            if Rotor(prop, section=sec, dbeta=db, cd_factor=m).solve(rpm)["CP"] < cpm:
                lo = m
            else:
                hi = m
        cf = 0.5 * (lo + hi)
    return db, cf


def compare():
    s9, s5 = Section(9.0), Section(5.0)
    models = [("Ncrit 9", Rotor(section=s9)), ("Ncrit 5", Rotor(section=s5))]
    db, cf = calibrate(section=s5)
    models.append(("calibrated", Rotor(section=s5, dbeta=db, cd_factor=cf)))
    print("RD-2's propeller (APC SF 10 x 4.7): BEMT with E63 sections against the UIUC data\n")
    print(f"Calibration on the 5,000 rpm static point: blade angle {db:+.2f} deg, "
          f"drag x {cf:.2f}\n")
    rpm_m, ct_m, cp_m = rotor.static()
    print("  rpm   CT meas  " + "  ".join(f"{n:>10s}" for n, _ in models) +
          "   CP meas  " + "  ".join(f"{n:>10s}" for n, _ in models))
    for rpm in (3000, 4000, 5000, 6000, 6500):
        res = [m.solve(rpm) for _, m in models]
        print(f"{rpm:5d}   {np.interp(rpm, rpm_m, ct_m):.4f}   " +
              "  ".join(f"{r['CT']:10.4f}" for r in res) +
              f"    {np.interp(rpm, rpm_m, cp_m):.4f}  " +
              "  ".join(f"{r['CP']:10.4f}" for r in res))

    rpm = rotor.rpm_for_thrust(rotor.PROP, rotor.RD2_T_HOVER)
    print(f"\nHover at the measured {rpm:.0f} rpm (measured: {rotor.RD2_T_HOVER:.2f} N, "
          f"{rotor.thrust_power(rotor.PROP, rpm)[1]:.1f} W):")
    for name, m in models:
        h = m.solve(rpm)
        print(f"  {name:10s}: thrust {h['T']:.2f} N, power {h['P']:.1f} W, FM {h['FM']:.3f}")
    h = models[1][1].solve(rpm)
    ri = h["rings"]
    i75 = int(np.argmin(abs(h["x"] - 0.75)))
    g = ri[i75]
    r75 = h["x"][i75] * models[1][1].R
    print(f"\nOne blade element (Ncrit 5 model) at r/R {h['x'][i75]:.3f} (r = {r75 * 1000:.1f} mm):")
    print(f"  chord {models[1][1].c[i75] * 1000:.1f} mm, beta {math.degrees(models[1][1].beta[i75]):.2f}"
          f" deg, sigma {g['sigma']:.4f}, tip-loss F {g['F']:.3f}")
    print(f"  axial u {g['u']:.2f} m/s, tangential {g['ut']:.2f} m/s (blade speed "
          f"{rpm * 2 * math.pi / 60 * r75:.2f}), W {g['W']:.2f} m/s, Re {g['Re']:,.0f}")
    print(f"  phi {math.degrees(g['phi']):.2f} deg, alpha {g['alpha']:.2f} deg, Cl {g['cl']:.3f},"
          f" Cd {g['cd']:.4f}, L/D {g['cl'] / g['cd']:.1f}")
    print(f"  dT/dr {g['dT']:.2f} N/m, dQ/dr {g['dQ']:.4f} N m/m")
    share = np.cumsum(h["dT"] * models[1][1].dx) / np.sum(h["dT"] * models[1][1].dx)
    print(f"  thrust from the inner half (r/R < 0.5): {np.interp(0.5, h['x'], share) * 100:.0f} %;"
          f" peak dT/dr at r/R {h['x'][np.argmax(h['dT'])]:.2f}")
    print(f"  Re along the blade: {min(r['Re'] for r in ri):,.0f} to {max(r['Re'] for r in ri):,.0f};"
          f" alpha {min(r['alpha'] for r in ri):.1f} to {max(r['alpha'] for r in ri):.1f} deg")

    for rpm_d, (J, ct, cp, eta) in sorted(rotor.dynamic().items()):
        if abs(rpm_d - 5018) > 20:
            continue
        print(f"\nForward flight at {rpm_d} rpm:   J    CT meas  CT Ncrit5  CT calib   eta meas  "
              "eta Ncrit5  eta calib")
        for j in (0.15, 0.25, 0.35, 0.45, 0.55):
            v = j * rpm_d / 60 * rotor.RD2_D
            a, b = models[1][1].solve(rpm_d, v), models[2][1].solve(rpm_d, v)
            print(f"                          {j:.2f}   {np.interp(j, J, ct):.4f}   {a['CT']:.4f}"
                  f"    {b['CT']:.4f}     {np.interp(j, J, eta):.3f}     {a['eta']:.3f}     "
                  f"{b['eta']:.3f}")


if __name__ == "__main__":
    compare()
