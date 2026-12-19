"""Choosing RD-2's KV (Section 13.3, Worked examples 13.6 and 13.7).

One stator (the MN2212's 22 x 13 mm), wound for 600 to 1,000 KV, on RD-2's 4S pack with its
10 x 4.7 propellers (Chapter 7's measured data). For each KV: hover current, duty and
efficiency; full-throttle rpm, thrust, T/W and currents; and what a 40 A battery-current cap
leaves. Then the two real MN2212 windings, and Chapter 1's 920 KV on 3S.
Run: python3 labs/ch13/select/kv_select.py
"""
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402

CAP = 40.0       # A from the battery: Chapter 12's pack is good for 39 A for 10 minutes


def capped(m, cap=CAP, cells=M.CELLS):
    lo, hi = 0.2, 1.0
    s = None
    for _ in range(40):
        d = 0.5 * (lo + hi)
        s = M.system_point(m, d, cells=cells)
        lo, hi = (d, hi) if s["i_tot"] < cap else (lo, d)
    s["duty"] = 0.5 * (lo + hi)
    return s


def row(m, cells=M.CELLS):
    h = M.thrust_point(m, M.RD2_W / 4, cells=cells)
    f = M.system_point(m, M.D_MAX, cells=cells)
    c = capped(m, cells=cells) if f["i_tot"] > CAP else f
    return dict(kv=m.kv, rm=m.rm, io=m.io, i_max=m.i_max, h_duty=h["duty"], h_im=h["i_m"],
                h_eff=h["eff"], h_pbatt=4 * h["p_batt"], f_rpm=f["rpm"],
                f_tw=4 * f["thrust"] / M.RD2_W, f_im=f["i_m"], f_itot=f["i_tot"],
                f_vbus=f["v_bus"], c_tw=4 * c["thrust"] / M.RD2_W, c_im=c["i_m"],
                c_rpm=c["rpm"], c_duty=c.get("duty", 1.0))


def main():
    M.RESULTS.mkdir(exist_ok=True)
    rows = [row(M.Motor.rewound(kv, base=780)) for kv in range(560, 1041, 20)]
    keys = list(rows[0])
    with open(M.RESULTS / "kv_sweep.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for r in rows:
            w.writerow([f"{r[k]:.5g}" for k in keys])
    print("KV   R mOhm  hover: duty  I_m  eff   P_batt | full: rpm  T/W  I_m  I_tot | 40 A: T/W I_m")
    for r in rows:
        if r["kv"] % 80 == 40 or r["kv"] in (780,):
            print(f"{r['kv']:5.0f} {r['rm']*1e3:6.0f} {r['h_duty']:9.3f} {r['h_im']:5.2f} "
                  f"{r['h_eff']*100:5.1f} {r['h_pbatt']:6.1f} | {r['f_rpm']:6.0f} {r['f_tw']:5.2f} "
                  f"{r['f_im']:5.1f} {r['f_itot']:5.1f} | {r['c_tw']:5.2f} {r['c_im']:5.1f}")
    print("\nReal motors on RD-2 (4S, 10 x 4.7):")
    for kv in (780, 920):
        r = row(M.Motor.mn2212(kv))
        m = M.MN2212[kv]
        print(f"  {m['name']}: hover {r['h_im']:.2f} A, duty {r['h_duty']:.3f}, {r['h_pbatt']:.1f} W; "
              f"full {r['f_rpm']:.0f} rpm, T/W {r['f_tw']:.2f}, {r['f_im']:.1f} A per motor "
              f"(rated {m['i_max']} A for 180 s), {r['f_itot']:.1f} A from the pack at "
              f"{r['f_vbus']:.2f} V; with a 40 A cap T/W {r['c_tw']:.2f} at {r['c_im']:.1f} A, "
              f"{r['c_rpm']:.0f} rpm, duty {r['c_duty']:.2f}")
    r3 = row(M.Motor.mn2212(920), cells=3)
    print(f"  KV920 on 3S (Chapter 1's choice, a 3S habit): hover duty {r3['h_duty']:.3f}, "
          f"{r3['h_im']:.2f} A; full {r3['f_rpm']:.0f} rpm, T/W {r3['f_tw']:.2f}, "
          f"{r3['f_im']:.1f} A per motor, {r3['f_itot']:.1f} A")
    print(f"  R30: a propeller rated above 1.1 x {row(M.Motor.mn2212(780))['f_rpm']:.0f} rpm")


if __name__ == "__main__":
    main()
