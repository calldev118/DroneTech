"""Step 4 of the method: choose RD-2's battery (Section 14.3, Worked example 14.7).

Four candidates, each flown through the whole chain (system.py): pack -> wiring -> ESCs -> motors
-> measured propeller, with the camera and gimbal switched on (6 W through BEC 2, ASSUMED until
Ch 35 measures it). For each:
  * all-up mass and the R1 (2.0 kg) and R12 (100 Wh per pack) checks
  * hover until 20 % is left (R62's RTL), new pack and end of life (80 % capacity, 1.5 x R),
    on a 40 C day at 1,000 m (R4's corner), at Leh in summer, and on a 5 C morning
  * thrust-to-weight with the 40 A cap at 100, 50 and 20 % charge; at 20 % in R4's corner;
    R35 asks for at least 1.68 (40 % reserve in an 8 m/s wind)
  * current per cell at the cap
Writes results/battery_options.csv and results/battery_traces.csv (voltage and T/W in flight).

    python3 method/battery_choice.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

P_CAMERA = 6.0 / 0.9       # W from the pack: camera and gimbal, 6 W at 5 V through BEC 2 (90 %)


def assess(key):
    p = S.PACKS[key]
    m = S.drone_mass(p)
    new = S.endurance(p, p_extra=P_CAMERA)
    eol = S.endurance(p, p_extra=P_CAMERA, q_scale=0.8, r_scale=1.5, q_set=0.8 * p.q_ah)
    r4 = S.endurance(p, rho=S.R4_RHO, t_air=40.0, p_extra=P_CAMERA)
    leh = S.endurance(p, rho=S.LEH_RHO, t_air=25.0, p_extra=P_CAMERA)
    cold = S.endurance(p, t_air=5.0, t0=5.0, p_extra=P_CAMERA)
    tw = {s: S.thrust_to_weight(p, soc=s) for s in (1.0, 0.5, 0.2)}
    tw_r4 = S.thrust_to_weight(p, soc=0.2, rho=S.R4_RHO, t_c=40.0)
    tw_eol = S.thrust_to_weight(p, soc=0.2, r_scale=1.5)
    return dict(key=key, name=p.name, short=p.short, mass=m, wh=p.wh, wh_each=p.wh_each,
                p=new["p"], t_new=new["t20"], t_eol=eol["t20"], t_r4=r4["t20"], t_leh=leh["t20"],
                t_cold=cold["t20"], tw100=tw[1.0]["tw"], tw50=tw[0.5]["tw"], tw20=tw[0.2]["tw"],
                tw20_r4=tw_r4["tw"], tw20_eol=tw_eol["tw"], i_cell=S.I_CAP / p.p,
                hover_i=new["p"] / new["hover"]["v_term"], hover_duty=new["hover"]["duty"], run=new["run"],
                pack=p)


def main():
    rows = [assess(k) for k in S.PACKS]
    print(f"R35 needs T/W >= {S.TW_WIND:.2f}; R3 needs >= {S.R3_MIN:.0f} min; R1 <= 2.0 kg; "
          f"R12 <= 100 Wh per pack")
    print(f"{'option':16s} {'mass':>6s} {'Wh':>6s} {'W':>6s} {'new':>5s} {'EOL':>5s} {'R4':>5s} "
          f"{'Leh':>5s} {'5C':>5s} | {'T/W100':>6s} {'50':>5s} {'20':>5s} {'20R4':>5s} "
          f"{'20EOL':>5s} {'A/cell':>6s}")
    for r in rows:
        print(f"{r['short']:16s} {r['mass'] * 1000:6.0f} {r['wh']:6.1f} {r['p']:6.1f} "
              f"{r['t_new']:5.1f} {r['t_eol']:5.1f} {r['t_r4']:5.1f} {r['t_leh']:5.1f} "
              f"{r['t_cold']:5.1f} | {r['tw100']:6.2f} {r['tw50']:5.2f} {r['tw20']:5.2f} "
              f"{r['tw20_r4']:5.2f} {r['tw20_eol']:5.2f} {r['i_cell']:6.0f}")
        flags = []
        if r["mass"] > S.R1_MASS:
            flags.append("fails R1")
        if r["wh_each"] > S.R12_WH:
            flags.append("fails R12")
        if r["t_new"] < S.R3_MIN:
            flags.append("fails R3 new")
        if r["t_eol"] < S.R3_MIN:
            flags.append("fails R3 at end of life")
        if r["tw20_r4"] < S.TW_WIND:
            flags.append("fails R35 at 20 % in R4's corner")
        print(f"{'':16s} hover {r['hover_i']:.1f} A from the pack (camera on), duty {r['hover_duty']:.3f}; "
              + ("; ".join(flags) if flags else "meets R1, R3, R12 and R35"))
    S.write_csv("battery_options.csv",
                ["key", "short", "mass_kg", "wh", "wh_each", "p_w", "t_new", "t_eol", "t_r4",
                 "t_leh", "t_cold", "tw100", "tw50", "tw20", "tw20_r4", "tw20_eol", "a_cell"],
                [(r["key"], r["short"], r["mass"], r["wh"], r["wh_each"], r["p"], r["t_new"],
                  r["t_eol"], r["t_r4"], r["t_leh"], r["t_cold"], r["tw100"], r["tw50"],
                  r["tw20"], r["tw20_r4"], r["tw20_eol"], r["i_cell"]) for r in rows])
    # voltage and thrust available along the flight, for the LiPo and the chosen Li-ion pair
    tr = []
    for r in rows:
        if r["key"] not in ("lipo5", "liion2"):
            continue
        run, p = r["run"], r["pack"]
        t_end = r["t_new"] * 60 / 0.8 * 1.0
        for k in range(0, len(run["t"]), 60):
            t = run["t"][k]
            if t > t_end:
                break
            soc = float(run["soc"][k])
            tw = S.thrust_to_weight(p, soc=max(soc, 0.02))["tw"] if k % 240 == 0 else np.nan
            tr.append((r["key"], t / 60, run["v"][k], run["v_cell"][k], run["i"][k], soc,
                       run["ah"][k] / p.q_ah, tw))
    S.write_csv("battery_traces.csv", ["key", "t_min", "v_pack", "v_cell", "i", "soc", "used",
                                       "tw"], tr)


if __name__ == "__main__":
    main()
