"""Lab 8.1: a performance tool for RD-2 (or any multirotor).

Power in hover, forward flight and climb from momentum theory with the tilted
rotor (Glauert), calibrated on the measured hover power of the real propeller
(Chapter 7). From the power curve: endurance, range, the best speeds, wind,
climb, top speed. Writes results/lab81.csv.

Run: python3 performance/rd2_perf.py
Use it for your own drone: change the arguments of Quad(...) at the bottom.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight as f  # noqa: E402
from flight import rotor  # noqa: E402

RESULTS = Path(__file__).resolve().parents[1] / "results"


class Quad:
    """A multirotor with n_rot equal rotors of the measured propeller."""

    def __init__(self, mass=f.RD2_MASS, rho=f.RHO0, cda=f.RD2_F, kappa=f.RD2_KAPPA,
                 eta=f.RD2_ETA_ME, e_wh=f.RD2_E_USABLE, n_rot=4, prop=rotor.PROP):
        self.mass, self.rho, self.cda, self.kappa = mass, rho, cda, kappa
        self.eta, self.e_wh, self.n, self.prop = eta, e_wh, n_rot, prop
        self.w = mass * f.G
        self.area = rotor.RD2_A
        t_h = self.w / n_rot
        self.rpm_h = rotor.rpm_for_thrust(prop, t_h, rho=rho)
        self.p_h = rotor.thrust_power(prop, self.rpm_h, rho=rho)[1]   # measured, per rotor
        self.v_h = math.sqrt(t_h / (2 * rho * self.area))
        self.p0 = self.p_h - kappa * t_h * self.v_h                    # profile power per rotor
        self.tip = math.pi * rotor.RD2_D * self.rpm_h / 60

    def inflow(self, t_rot, v_par, v_perp):
        """Induced velocity from v = v_h^2 / sqrt(v_par^2 + (v_perp + v)^2) (bisection)."""
        vh2 = t_rot / (2 * self.rho * self.area)
        lo, hi = 0.0, math.sqrt(vh2) * 1.5 + 1e-9
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            if mid * math.sqrt(v_par ** 2 + (v_perp + mid) ** 2) > vh2:
                hi = mid
            else:
                lo = mid
        return 0.5 * (lo + hi)

    def power(self, v, vc=0.0):
        """Shaft and battery power for airspeed v (m/s) and climb rate vc (m/s, >= 0)."""
        d = 0.5 * self.rho * v ** 2 * self.cda                 # body drag, horizontal
        dz = 0.5 * self.rho * vc ** 2 * self.cda               # body drag, vertical (climb)
        thrust = math.hypot(d, self.w + dz)
        alpha = math.atan2(d, self.w + dz)                      # forward tilt of the rotors
        t_rot = thrust / self.n
        v_perp = v * math.sin(alpha) + vc * math.cos(alpha)     # air through the disk
        v_par = abs(v * math.cos(alpha) - vc * math.sin(alpha))  # air across the disk
        vi = self.inflow(t_rot, v_par, v_perp)
        mu = v_par / self.tip
        p_ind = self.n * self.kappa * t_rot * vi
        p_prof = self.n * self.p0 * (1 + 4.65 * mu ** 2)
        p_par = d * v
        p_climb = (self.w + dz) * vc
        p = p_ind + p_prof + p_par + p_climb
        return dict(v=v, vc=vc, tilt=math.degrees(alpha), vi=vi, p_ind=p_ind, p_prof=p_prof,
                    p_par=p_par, p_climb=p_climb, p=p, p_el=p / self.eta,
                    endurance=self.e_wh / (p / self.eta) * 60, thrust_rot=t_rot)

    def best_speeds(self, headwind=0.0, v_max=22.0):
        vs = [i * 0.05 for i in range(int(v_max / 0.05) + 1)]
        pts = [self.power(v) for v in vs]
        be = min(pts, key=lambda r: r["p"])
        br = max((r for r in pts if r["v"] > headwind), key=lambda r: (r["v"] - headwind) / r["p"])
        rng = (br["v"] - headwind) * br["endurance"] * 60 / 1000
        return be, br, rng

    def thrust_max(self, v_perp, rpm_max):
        """Most thrust of one rotor at rpm_max when air flows through the disk at v_perp.

        Uses the measured thrust coefficient against advance ratio J = v_perp / (n D)
        (static test at J = 0, then the forward-flight run closest to rpm_max)."""
        runs = rotor.dynamic(self.prop)
        j, ct = runs[min(runs, key=lambda r: abs(r - rpm_max))][:2]
        r, ct_s, _ = rotor.static(self.prop)
        jj = np.concatenate(([0.0], j))
        cc = np.concatenate(([np.interp(rpm_max, r, ct_s)], ct))
        n = rpm_max / 60
        jv = v_perp / (n * rotor.RD2_D)
        if jv <= jj[-1]:
            ct_v = np.interp(jv, jj, cc)
        else:                                  # beyond the tunnel's last point: extend the slope
            ct_v = cc[-1] + (cc[-1] - cc[-3]) / (jj[-1] - jj[-3]) * (jv - jj[-1])
        return max(ct_v, 0.0) * self.rho * n ** 2 * rotor.RD2_D ** 4

    def thrust_ok(self, v, vc, rpm_max):
        """True if the rotors at rpm_max can make the thrust needed at airspeed v, climb vc."""
        r = self.power(v, vc)
        a = math.radians(r["tilt"])
        v_perp = v * math.sin(a) + vc * math.cos(a)
        return self.thrust_max(v_perp, rpm_max) >= r["thrust_rot"]

    def max_climb_thrust(self, rpm_max, v=0.0):
        lo, hi = 0.0, 30.0
        if not self.thrust_ok(v, 0.0, rpm_max):
            return None
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.thrust_ok(v, mid, rpm_max) else (lo, mid)
        return lo

    def max_speed_thrust(self, rpm_max):
        lo, hi = 5.0, 40.0
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.thrust_ok(mid, 0.0, rpm_max) else (lo, mid)
        return lo

    def max_climb(self, p_avail):
        lo, hi = 0.0, 30.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.power(0, mid)["p"] < p_avail else (lo, mid)
        return lo

    def max_speed(self, p_avail):
        lo, hi = 10.0, 60.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.power(mid)["p"] < p_avail else (lo, mid)
        return lo


def main():
    q = Quad()
    print(f"RD-2 at sea level: hover {q.rpm_h:,.0f} rpm, measured {q.p_h:.2f} W per rotor;"
          f" v_h {q.v_h:.2f} m/s, induced {q.kappa:.2f} x ideal = {q.kappa * q.w / 4 * q.v_h:.2f} W,"
          f" profile {q.p0:.2f} W, tip speed {q.tip:.1f} m/s")
    print(" V   tilt   v_i   P_ind  P_prof  P_par  P_shaft  P_batt  endur  range")
    rows = []
    for v in range(0, 21, 2):
        r = q.power(v)
        rng = v * r["endurance"] * 60 / 1000
        rows.append(r | {"range_km": rng})
        print(f"{v:2d} {r['tilt']:5.1f} {r['vi']:6.2f} {r['p_ind']:6.1f} {r['p_prof']:7.1f}"
              f" {r['p_par']:6.1f} {r['p']:8.1f} {r['p_el']:7.1f} {r['endurance']:6.1f} {rng:6.2f}")
    be, br, rng = q.best_speeds()
    print(f"best endurance: {be['v']:.1f} m/s, {be['p_el']:.1f} W, {be['endurance']:.1f} min"
          f" (hover {q.power(0)['endurance']:.1f} min)")
    print(f"best range: {br['v']:.1f} m/s, {br['p_el']:.1f} W, {rng:.2f} km")
    for hw in (4, 8):
        _, brw, rngw = q.best_speeds(headwind=hw)
        print(f"  into a {hw} m/s headwind: fly at {brw['v']:.1f} m/s airspeed, ground range {rngw:.2f} km"
              f" (at the calm-air best speed: {(br['v'] - hw) * br['endurance'] * 60 / 1000:.2f} km)")
    r8 = q.power(8)
    print(f"R5: holding position in an 8 m/s wind = flying at 8 m/s: {r8['p_el']:.1f} W,"
          f" {r8['endurance']:.1f} min, tilt {r8['tilt']:.1f} deg")
    # full power: the propeller at the rpm that gives T/W 2 (Ch 7)
    rpm_max = rotor.rpm_for_thrust(rotor.PROP, 2 * q.w / 4)
    p_avail = 4 * rotor.thrust_power(rotor.PROP, rpm_max)[1]
    print(f"full power (T/W 2, {rpm_max:,.0f} rpm): {p_avail:.0f} W shaft;"
          f" power alone would allow a {q.max_climb(p_avail):.1f} m/s climb and {q.max_speed(p_avail):.1f} m/s;")
    print(f"  but the propeller's thrust falls as air rushes through it: max climb"
          f" {q.max_climb_thrust(rpm_max):.1f} m/s, top level speed {q.max_speed_thrust(rpm_max):.1f} m/s")
    # cases
    print("\ncase                  hover W  hover min  best-endur m/s  min   best-range m/s  km")
    cases = [("sea level, 1.762 kg", Quad()), ("sea level, 2.0 kg (R1)", Quad(mass=2.0)),
             ("R4 corner (rho 1.000)", Quad(rho=1.225 * 0.816)), ("Leh summer (rho 0.766)", Quad(rho=1.225 * 0.625))]
    out = []
    for name, c in cases:
        h = c.power(0)
        be, br, rng = c.best_speeds()
        print(f"{name:22s} {h['p_el']:7.1f} {h['endurance']:9.1f} {be['v']:14.1f} {be['endurance']:6.1f}"
              f" {br['v']:14.1f} {rng:5.2f}")
        out.append([name, round(h["p_el"], 1), round(h["endurance"], 1), round(be["v"], 1),
                    round(be["endurance"], 1), round(br["v"], 1), round(rng, 2)])
    RESULTS.mkdir(exist_ok=True)
    with open(RESULTS / "lab81.csv", "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["case", "hover_W", "hover_min", "v_best_endurance", "best_endurance_min",
                     "v_best_range", "range_km"])
        wr.writerows(out)
    with open(RESULTS / "rd2_power_curve.csv", "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    print(f"wrote {RESULTS / 'lab81.csv'}")


if __name__ == "__main__":
    main()
