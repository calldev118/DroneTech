"""Flight-time estimation for RD-2 (Section 14.4).

1. Battery size against flight time, LiPo and Li-ion, with RD-2's frame fixed: the pack grows,
   the drone gets heavier, hover power rises as mass^1.5. Each point is a full run of the
   equivalent-circuit pack (Chapter 12) feeding the chain (system.py) until 20 % is left.
2. A real mission instead of a hover: survey a farm 600 m away and come back. Power in each
   phase comes from Chapter 8's forward-flight model, scaled so that its hover equals this
   chapter's chain (battery power, avionics and camera included). The pack is simulated through
   the whole profile; we read what is left at touchdown.
Writes results/size_sweep.csv, results/mission.csv and results/mission_phases.csv.

    python3 endurance/flight_time.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402
from rd2_perf import Quad  # noqa: E402   Chapter 8 (system.py puts it on the path)

P_CAMERA = 6.0 / 0.9                       # W from the pack (camera + gimbal on BEC 2)
G_PER_AH = {"LiPo": 104.0, "Li-ion": 1000 * 8 * 0.070 * 1.10 / 8.4}   # g of pack per Ah
LEAD_G = S.PARALLEL_LEAD_KG * 1000


def pack_for(chem, ah):
    """A pack of this chemistry and capacity (a 4S pack of the model cell, scaled)."""
    if chem == "LiPo":
        return S.Pack(f"LiPo {ah:.1f} Ah", S.lipo_cell(ah), 4, 1, 1, G_PER_AH[chem] * ah / 1000,
                      7 * ah, S.LIPO_AREA * (ah / 5) ** 0.67, "LiPo")
    p = ah / S.P45B_CELL["q_ah"]               # parallel count, may be fractional for the curve
    cell = dict(S.P45B_CELL)
    return S.Pack(f"Li-ion {ah:.1f} Ah", cell, 4, p, max(1, round(p)),
                  (G_PER_AH[chem] * ah + (LEAD_G if p > 1.5 else 0)) / 1000, 45 * p,
                  S.LIION_AREA_EACH * p, "Li-ion")


def sweep():
    rows = []
    for chem, ahs in (("LiPo", np.arange(2.0, 13.01, 1.0)), ("Li-ion", np.arange(2.1, 21.1, 2.1))):
        for ah in ahs:
            pk = pack_for(chem, ah)
            m = S.drone_mass(pk)
            e = S.endurance(pk, m, p_extra=P_CAMERA)
            rows.append((chem, ah, pk.wh, pk.mass, m, e["p"], e["t20"]))
            print(f"  {chem:6s} {ah:5.1f} Ah {pk.wh:6.1f} Wh pack {pk.mass * 1000:5.0f} g drone "
                  f"{m * 1000:5.0f} g: {e['p']:6.1f} W, {e['t20']:5.1f} min")
    S.write_csv("size_sweep.csv", ["chem", "ah", "wh", "pack_kg", "mass_kg", "p_w", "t20_min"],
                rows)


# ---- the mission --------------------------------------------------------------------------------
MISSION = [  # phase, seconds, airspeed m/s, climb m/s (negative: descent)
    ("Take-off, climb to 60 m", 24, 0.0, 2.5),
    ("Transit 600 m", 60, 10.0, 0.0),
    ("Survey, 4.5 km of lines", 900, 5.0, 0.0),
    ("Hover for oblique photos", 120, 0.0, 0.0),
    ("Return 600 m", 60, 10.0, 0.0),
    ("Descend at 1.5 m/s (R32)", 40, 0.0, -1.5),
]


def phase_powers(pk, m):
    """Battery power (W) in each phase: Chapter 8's shaft power, scaled to the chain's hover."""
    q = Quad(mass=m)
    h = S.hover(pk, m)
    p_rot_hover = h["p_term"] - S.I_AV * h["v_term"]          # rotor share of the pack's power
    k = p_rot_hover / q.power(0.0)["p"]                      # battery W per shaft W in hover
    out = []
    for name, dur, v, vc in MISSION:
        if vc >= 0:
            shaft = q.power(v, vc)["p"]
        else:                                                # slow descent: about hover power
            shaft = q.power(0.0)["p"] * 0.95
        out.append((name, dur, v, vc, k * shaft + S.I_AV * h["v_term"] + P_CAMERA))
    return out


def mission(key):
    pk = S.PACKS[key]
    m = S.drone_mass(pk)
    ph = phase_powers(pk, m)
    edges = np.cumsum([0] + [d for _, d, _, _, _ in ph])

    def load(t):
        for (name, d, v, vc, p), t0 in zip(ph, edges[:-1]):
            if t < t0 + d:
                return "P", p
        return "P", ph[-1][4]

    r = pk.simulate(load, t_end=float(edges[-1]), dt=0.5)
    left = 1 - r["ah"][-1] / pk.q_ah
    return pk, m, ph, r, left


def main():
    print("1. Battery size against hover time (RD-2's frame, motors and propellers fixed)")
    sweep()
    print("\n2. Survey mission (total "
          f"{sum(d for _, d, _, _ in MISSION) / 60:.1f} min)")
    rows, prow = [], []
    for key in ("lipo5", "liion2"):
        pk, m, ph, r, left = mission(key)
        print(f"  {pk.name}, {m * 1000:.0f} g")
        for name, d, v, vc, p in ph:
            print(f"     {name:28s} {d:5.0f} s  {p:6.1f} W")
            prow.append((key, name, d, v, vc, p))
        ok = "lands above the 20 % RTL" if left >= 0.2 else "the 20 % RTL fires before the end"
        print(f"     energy {r['wh'][-1]:.1f} Wh; left at touchdown {left:.0%} ({ok}); "
              f"lowest cell {r['v_cell'].min():.2f} V")
        for k in range(0, len(r["t"]), 10):
            rows.append((key, r["t"][k] / 60, r["v"][k], r["i"][k], 1 - r["ah"][k] / pk.q_ah))
    S.write_csv("mission.csv", ["key", "t_min", "v_pack", "i_a", "left"], rows)
    S.write_csv("mission_phases.csv", ["key", "phase", "s", "v", "vc", "p_w"], prow)


if __name__ == "__main__":
    main()
