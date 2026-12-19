"""Check a real motor spec sheet with physics (Section 13.3, Worked example 13.5).

T-Motor's MN2212 V2.0 page has two bench tables, both with the "9545B" propeller. Four checks
need nothing but the numbers on the page:
  1. power = volts x amps, and efficiency (g/W) = thrust / power;
  2. a propeller's thrust goes as rpm^2, so T / rpm^2 should be the same in every row;
  3. its power goes as rpm^3 (losses spoil this a little), so P / rpm^3 should be nearly constant;
  4. the thrust coefficient C_T = T / (rho n^2 D^4) of a two-blade 9.5-inch propeller should lie
     where measured propellers lie (0.10 to 0.16 in Chapter 7's UIUC files).
Then 5. the voltage budget at 100 % throttle against the first-order model.
Run: python3 labs/ch13/specsheet/spec_check.py
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402

RHO = 1.225


def main():
    M.RESULTS.mkdir(exist_ok=True)
    out = []
    for kv, tab in M.MN2212_TEST.items():
        v, d = tab["volts"], tab["prop_in"] * 0.0254
        print(f"KV{kv} at {v} V, 9.5 x 4.5 propeller")
        print("  thr   P=VI   page   g/W   T/rpm^2   P/rpm^3    C_T")
        ks, ps = [], []
        for thr, i, p, g, rpm in tab["rows"]:
            k = g / rpm ** 2 * 1e6           # grams per (1000 rpm)^2
            pk = p / (rpm / 1000) ** 3
            n = rpm / 60
            ct = g / 1000 * M.G / (RHO * n * n * d ** 4)
            ks.append(k)
            ps.append(pk)
            out.append((kv, thr, i, p, g, rpm, v * i, g / p, k, pk, ct))
            print(f"  {thr:3d} {v*i:7.2f} {p:7.2f} {g/p:5.2f} {k:8.2f} {pk:9.3f} {ct:7.3f}")
        ks = np.array(ks)
        med = np.median(ks)
        bad = np.argmax(np.abs(ks - med) / med)
        thr, i, p, g, rpm = tab["rows"][bad]
        rpm_fix = 1000 * np.sqrt(g / med)
        rpm_fix_p = 1000 * (p / np.median(ps)) ** (1 / 3)
        print(f"  odd row: {thr} %: T/rpm^2 {ks[bad]:.2f} vs median {med:.2f} "
              f"({(ks[bad]/med-1)*100:+.0f} %). Thrust says {rpm_fix:.0f} rpm, power says "
              f"{rpm_fix_p:.0f} rpm, page says {rpm}")
    # compare the two tables at the same rpm
    k780 = np.median([r[8] for r in out if r[0] == 780])
    k920 = np.median([r[8] for r in out if r[0] == 920])
    ct780 = np.median([r[10] for r in out if r[0] == 780])
    ct920 = np.median([r[10] for r in out if r[0] == 920])
    print(f"\nSame propeller, both tables: T/rpm^2 {k780:.2f} vs {k920:.2f} g/krpm^2 "
          f"(KV780 table {k780/k920*100-100:+.0f} %); C_T {ct780:.3f} vs {ct920:.3f}")
    print("Chapter 7's UIUC two-blade propellers: static C_T 0.10 to 0.16; APC 10x4.7 SF 0.11-0.13")

    # 5. the voltage budget at 100 % throttle
    print("\nVoltage budget at 100 % throttle (duty 1 assumed):")
    for kv, tab in M.MN2212_TEST.items():
        m = M.Motor.mn2212(kv)
        thr, i, p, g, rpm = tab["rows"][-1]
        e = rpm / kv
        ir = i * m.rm
        dv = m.comm_drop(rpm, i)
        esc = i * M.R_ESC
        miss = tab["volts"] - e - ir - dv - esc
        print(f"  KV{kv}: supply {tab['volts']} V = back-EMF {e:.2f} + I R {ir:.2f} + commutation "
              f"{dv:.2f} + ESC {esc:.2f} + unexplained {miss:.2f} V ({miss/tab['volts']*100:.0f} %)")
        print(f"         the model alone would give {kv*(tab['volts']-ir-dv-esc):.0f} rpm at {i} A "
              f"(page {rpm})")
    with open(M.RESULTS / "spec_check.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kv", "throttle", "amps", "watts_page", "grams", "rpm", "watts_vi", "g_per_w",
                    "g_per_krpm2", "w_per_krpm3", "ct"])
        for r in out:
            w.writerow([f"{x:.5g}" for x in r])


if __name__ == "__main__":
    main()
