"""The motor model at work (Section 13.3): curves, efficiency map, losses, real-motor checks.

1. Torque-speed, current and efficiency at full duty on 15.0 V, against the propeller's load.
2. The efficiency map (motor only) over speed and torque, with RD-2's operating points.
3. Where the power goes in hover: battery -> wiring -> ESC -> copper -> iron -> shaft.
4. The current for best efficiency, I* = sqrt(Io V / R), against RD-2's hover current.
Run: python3 labs/ch13/model/curves.py   (writes results/curves_*.csv)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402

V_BUS = 15.0


def full_duty_curve(m, v=V_BUS, comm=True):
    """Current, torque, output power and efficiency against rpm at full duty (no ESC, ideal bus)."""
    rows = []
    for rpm in np.linspace(0, m.kv * v, 300):
        k_l = m.comm_drop(rpm, 1.0) if comm else 0.0
        i = (v - m.e(rpm)) / (m.rm + k_l)
        q = max(0.0, m.kt * (i - m.io))
        p_out = q * rpm * M.RPM2RAD
        p_in = p_out + i * i * m.rm + m.io * m.e(rpm)
        rows.append((rpm, i, q, p_out, p_out / p_in if p_in > 0 else 0.0))
    return np.array(rows)


def main():
    M.RESULTS.mkdir(exist_ok=True)
    m = M.Motor.mn2212(780)
    print(f"{m.name}: Kt {m.kt:.5f} N m/A, Rm {m.rm} ohm, Io {m.io} A, L_ll {m.l_ll*1e6:.1f} uH")

    # 1. curves at full duty
    c = full_duty_curve(m)
    c0 = full_duty_curve(m, comm=False)
    prop = np.array([M.prop_torque(r)[0] if r > 300 else 0.0 for r in c[:, 0]])
    k = np.argmin(np.abs(c[:, 2] - prop) + (c[:, 0] < 1000) * 9)
    print(f"1. stall current {c[0,1]:.1f} A (!), no-load {c[-1,0]:.0f} rpm; propeller meets the "
          f"curve at {c[k,0]:.0f} rpm, {c[k,2]:.3f} N m, {c[k,1]:.1f} A, eff {c[k,4]*100:.1f} %")
    imax = np.argmax(c[:, 3])
    ieff = np.argmax(c[:, 4])
    print(f"   most power {c[imax,3]:.0f} W at {c[imax,0]:.0f} rpm ({c[imax,1]:.0f} A); best efficiency "
          f"{c[ieff,4]*100:.1f} % at {c[ieff,0]:.0f} rpm, {c[ieff,1]:.2f} A")
    with open(M.RESULTS / "curves_fullduty.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["rpm", "i", "q", "p_out", "eff", "i_noL", "q_noL", "q_prop"])
        for a, b, p in zip(c, c0, prop):
            w.writerow([f"{x:.5g}" for x in (*a, b[1], b[2], p)])

    # 2. efficiency map of the motor alone
    rpms = np.linspace(500, 10000, 120)
    qs = np.linspace(0.002, 0.25, 120)
    R, Q = np.meshgrid(rpms, qs)
    I = Q / m.kt + m.io
    P_out = Q * R * M.RPM2RAD
    EFF = P_out / (P_out + I * I * m.rm + m.io * R / m.kv)
    np.savez(M.RESULTS / "curves_effmap.npz", rpm=R, q=Q, eff=EFF, i=I)
    pts = {}
    h = M.thrust_point(m, M.RD2_W / 4)
    pts["hover"] = (h["rpm"], h["torque"], h["eff"])
    for name, cap in (("40 A cap", 40.0),):
        lo, hi = 0.3, 1.0
        for _ in range(40):
            d = 0.5 * (lo + hi)
            s = M.system_point(m, d)
            lo, hi = (d, hi) if s["i_tot"] < cap else (lo, d)
        pts[name] = (s["rpm"], s["torque"], s["eff"])
    f_ = M.system_point(m, 1.0)
    pts["full"] = (f_["rpm"], f_["torque"], f_["eff"])
    print("2. operating points (rpm, N m, motor efficiency):")
    for k_, v in pts.items():
        print(f"   {k_:9s} {v[0]:6.0f} {v[1]:.4f} {v[2]*100:5.1f} %")
    with open(M.RESULTS / "curves_points.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["point", "rpm", "q", "eff"])
        for k_, v in pts.items():
            w.writerow([k_, f"{v[0]:.1f}", f"{v[1]:.5f}", f"{v[2]:.4f}"])

    # 3. where the power goes in hover (one motor's share of the whole chain)
    s = h
    r_pack = M.R_PACK
    i_tot = s["i_tot"]
    p_pack = i_tot ** 2 * r_pack / 4
    p_shared = i_tot ** 2 * M.R_SHARED / 4
    p_leads = s["i_b"] ** 2 * M.R_ESC_LEADS
    chain = [("Cells (inside the pack)", p_pack), ("Shared wiring and PDB", p_shared),
             ("XT30 and ESC leads", p_leads), ("ESC (MOSFETs, switching)", s["p_esc"]),
             ("Motor copper I^2 R", s["p_cu"]), ("Motor iron, bearings (Io E)", s["p_noload"]),
             ("Shaft power to the propeller", s["p_shaft"])]
    total = sum(p for _, p in chain)
    print(f"3. hover, one motor: duty {s['duty']:.3f}, motor {s['i_m']:.2f} A at {s['v_m']:.2f} V, "
          f"battery {s['i_b']:.2f} A at {s['v_bus']:.2f} V")
    for name, p in chain:
        print(f"   {name:30s} {p:6.2f} W  {p/total*100:5.1f} %")
    print(f"   total from the cells' EMF {total:.1f} W; motor+ESC efficiency "
          f"{s['p_shaft']/(s['p_shaft']+s['p_cu']+s['p_noload']+s['p_esc'])*100:.1f} % "
          f"(Chapters 1-12 assumed 80 %)")
    with open(M.RESULTS / "curves_losses.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "watts"])
        for name, p in chain:
            w.writerow([name, f"{p:.3f}"])

    # 4. best-efficiency current at the hover voltage
    i_star = math.sqrt(m.io * s["v_m"] / m.rm)
    print(f"4. I* = sqrt(Io V / R) = sqrt({m.io} x {s['v_m']:.2f} / {m.rm}) = {i_star:.2f} A "
          f"vs hover {s['i_m']:.2f} A")
    for kv in (780, 920):
        mm = M.Motor.mn2212(kv)
        hh = M.thrust_point(mm, M.RD2_W / 4)
        print(f"   {mm.name}: hover {hh['i_m']:.2f} A at {hh['v_m']:.2f} V, motor eff "
              f"{hh['eff']*100:.1f} %, battery {4*hh['p_batt']:.1f} W")


if __name__ == "__main__":
    main()
