"""Lab 43.2: a trade study (make or buy RD-2's flight controller) and RD-2's N2 chart.

Part 1, trade study. For a production RD-2, four flight controllers are compared
on six criteria: buy a Pixhawk 6C, a Pixhawk 6X or a Cube Orange+, or make our own
board laid out by Chapter 19's methods. Weights come from pairwise comparisons (the analytic
hierarchy process, AHP: the principal eigenvector, with Saaty's consistency ratio).
Scores are 1 to 5 against written anchors. The ranking is then shaken: 20,000 weight
sets drawn around the chosen ones (a Dirichlet distribution) give the probability
that each option comes first, and a sweep finds the weight on supply-chain control
at which the winner changes. All scores and prices are ASSUMED (Section 43.2).

Part 2, architecture. RD-2's eleven subsystems and every interface between them,
as an N2 matrix (a row's outputs go to the columns) and an interface list that is
the skeleton of RD-2's interface control document (ICD). Each interface names the
requirement that fixed it.

    tools/venv/bin/python labs/ch43/trade.py

Writes results/trade.json.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

CRITERIA = ["cost", "time", "robust", "rid", "supply", "support"]
LONG = dict(cost="unit cost at 500 a year", time="NRE and time to market",
            robust="redundancy and robustness", rid="Remote ID readiness",
            supply="supply-chain control", support="ecosystem and support")
# Pairwise judgements a[i][j]: how much more important i is than j (1-9 scale).
# Upper triangle only; the lower is 1/a. Our judgement for a small Indian maker.
PAIRS = {("cost", "time"): 2, ("cost", "robust"): 1, ("cost", "rid"): 3,
         ("cost", "supply"): 1, ("cost", "support"): 2,
         ("time", "robust"): 1 / 2, ("time", "rid"): 2, ("time", "supply"): 1 / 2,
         ("time", "support"): 1, ("robust", "rid"): 3, ("robust", "supply"): 1,
         ("robust", "support"): 2, ("rid", "supply"): 1 / 3,
         ("rid", "support"): 1 / 2, ("supply", "support"): 2}
RI = {3: 0.58, 4: 0.90, 5: 1.12, 6: 1.24, 7: 1.32}   # Saaty's random index

# Scores 1-5 (5 best). ASSUMED, with the reason in NOTES.
OPTIONS = {
    "Pixhawk 6C": dict(cost=3, time=5, robust=3, rid=2, supply=2, support=5),
    "Pixhawk 6X": dict(cost=2, time=5, robust=5, rid=5, supply=2, support=5),
    "Cube Orange+": dict(cost=1, time=5, robust=5, rid=5, supply=3, support=4),
    "Own board": dict(cost=5, time=1, robust=3, rid=4, supply=5, support=2),
}
NOTES = {
    "cost": "6C about Rs 28,000 bare (listed Rs 33,560 with PM02), 6X about "
            "Rs 45,000, Cube about Rs 60,000, own board about Rs 9,000 at "
            "500 a year (ASSUMED)",
    "time": "bought: today; own board: 9 months and about Rs 15 lakh of design, "
            "layout, test and certification work (ASSUMED)",
    "robust": "6C two IMUs; 6X and Cube three, isolated and heated; own board "
              "two (laid out by Chapter 19's methods)",
    "rid": "ArduPilot -ODID builds exist for 6X and Cube Orange, not 6C "
           "(Chapter 42); own board: our own build",
    "supply": "single foreign source for each bought board; own board: our "
              "design, Indian assembly, chips from several makers",
    "support": "Pixhawk and Cube: large user base; own board: only us",
}


def ahp(pairs=PAIRS, crit=CRITERIA):
    n = len(crit)
    a = np.ones((n, n))
    for (i, j), v in pairs.items():
        a[crit.index(i), crit.index(j)] = v
        a[crit.index(j), crit.index(i)] = 1 / v
    vals, vecs = np.linalg.eig(a)
    k = int(np.argmax(vals.real))
    w = np.abs(vecs[:, k].real)
    w /= w.sum()
    lam = vals[k].real
    ci = (lam - n) / (n - 1)
    return dict(zip(crit, w)), lam, ci, ci / RI[n]


def totals(w, options=OPTIONS):
    return {k: sum(w[c] * s[c] for c in w) for k, s in options.items()}


def shake(w, n=20000, conc=60.0, seed=43):
    """Probability of ranking first when the weights wobble around w."""
    rng = np.random.default_rng(seed)
    crit = list(w)
    draws = rng.dirichlet([w[c] * conc for c in crit], size=n)
    m = np.array([[OPTIONS[o][c] for c in crit] for o in OPTIONS])
    best = np.argmax(draws @ m.T, axis=1)
    names = list(OPTIONS)
    return {names[i]: float(np.mean(best == i)) for i in range(len(names))}


def sweep(w, crit="supply", steps=101):
    """Winner as the weight on one criterion runs 0..1 (others kept in ratio)."""
    rest = {c: v for c, v in w.items() if c != crit}
    s_rest = sum(rest.values())
    out, last, switch = [], None, []
    for x in np.linspace(0, 1, steps):
        ww = {c: v / s_rest * (1 - x) for c, v in rest.items()}
        ww[crit] = x
        t = totals(ww)
        win = max(t, key=t.get)
        out.append((round(float(x), 2), win))
        if last and win != last:
            switch.append((round(float(x), 2), last, win))
        last = win
    return out, switch


# ---- Part 2: N2 chart and interfaces --------------------------------------------
SUBS = ["BAT", "PROP", "FC", "GNSS", "RC", "TEL", "COMP", "PAY", "RNG", "RID",
        "FRM"]
SUB_NAMES = dict(BAT="Battery and power (packs, PM02, PDB, BECs)",
                 PROP="Propulsion (4 ESCs, motors, propellers)",
                 FC="Flight controller (Pixhawk 6C)",
                 GNSS="GNSS receiver and compass (mast)",
                 RC="RC receiver (ExpressLRS 2.4 GHz)",
                 TEL="Telemetry radio", COMP="Companion (Raspberry Pi 5)",
                 PAY="Payload pod (SIYI ZT6)", RNG="Rangefinder (TFmini-S)",
                 RID="Remote ID module (reserved)", FRM="Frame and landing gear")
# (from, to, kind, what flows and how, requirement)
IFACES = [
    ("BAT", "PROP", "power", "4S 12.0-16.8 V, XT30 per arm, 18 AWG", "R55"),
    ("BAT", "FC", "power", "PM02 5.2 V 3 A to POWER1; V and I sense", "R75"),
    ("BAT", "FC", "power", "BEC 2, 5 V 2 A to POWER2 (backup)", "R56"),
    ("BAT", "COMP", "power", "5 V converter for the Pi 5, own fuse", "R181"),
    ("BAT", "PAY", "power", "pack voltage to the pod, own fuse", "R219"),
    ("FC", "PROP", "signal", "DShot600, one wire per ESC", "R67"),
    ("PROP", "FC", "data", "bidirectional DShot rpm and telemetry", "R112"),
    ("GNSS", "FC", "data", "UART, UBX at 115,200 baud, 10 Hz", "R95"),
    ("GNSS", "FC", "data", "I2C compass on the mast", "R51"),
    ("RC", "FC", "data", "CRSF, 420,000 baud, 250 Hz frames", "R90"),
    ("FC", "RC", "data", "CRSF telemetry to the handset", "R90"),
    ("TEL", "FC", "data", "MAVLink 2, 57,600 baud (TELEM1)", "R95"),
    ("FC", "TEL", "data", "MAVLink 2 streams within a third of the link",
     "R166"),
    ("COMP", "FC", "data", "MAVLink 2, 921,600 baud (TELEM2)", "R182"),
    ("FC", "COMP", "data", "MAVLink 2 telemetry, time sync", "R182"),
    ("FC", "PAY", "data", "serial gimbal control (MNT1_TYPE 8)", "R219"),
    ("PAY", "COMP", "data", "Ethernet: video stream and pod control", "R219"),
    ("RNG", "FC", "data", "UART, TFmini-S distance (RNGFND1_TYPE 20)", "R102"),
    ("FC", "RID", "data", "MAVLink OpenDroneID messages (serial)", "R290"),
    ("BAT", "RID", "power", "5 V from BEC 2", "R290"),
    ("FRM", "PROP", "mech", "motor mounts rev B, M3 at 0.8 N m", "R48"),
    ("FRM", "FC", "mech", "isolated mount, natural frequency ~30 Hz", "R23"),
    ("FRM", "GNSS", "mech", "mast 115 mm above the top plate", "R77"),
    ("FRM", "BAT", "mech", "battery rails, CG marks", "R47"),
    ("FRM", "PAY", "mech", "pod mount and longer legs", "R224"),
]


def n2():
    m = [[[] for _ in SUBS] for _ in SUBS]
    for a, b, kind, what, req in IFACES:
        m[SUBS.index(a)][SUBS.index(b)].append(kind)
    deg = {s: sum(1 for a, b, *_ in IFACES if s in (a, b)) for s in SUBS}
    pairs = {(min(a, b), max(a, b)) for a, b, *_ in IFACES}
    return m, deg, len(pairs)


def main():
    w, lam, ci, cr = ahp()
    t = totals(w)
    rank = sorted(t, key=t.get, reverse=True)
    p1 = shake(w)
    sw, switch = sweep(w)
    sw_cost, switch_cost = sweep(w, "cost")
    m, deg, n_pairs = n2()
    out = dict(
        weights={c: round(v, 4) for c, v in w.items()}, lambda_max=round(lam, 4),
        ci=round(ci, 4), cr=round(cr, 4), totals={k: round(v, 3) for k, v in
                                                  t.items()},
        rank=rank, p_first=p1, switch_supply=switch, switch_cost=switch_cost,
        notes=NOTES, options=OPTIONS, long=LONG,
        subs=SUBS, sub_names=SUB_NAMES, ifaces=IFACES, n2=m, degree=deg,
        n_ifaces=len(IFACES), n_pairs=n_pairs,
        possible_pairs=len(SUBS) * (len(SUBS) - 1) // 2)
    RES.mkdir(exist_ok=True)
    (RES / "trade.json").write_text(json.dumps(out, indent=1))
    print("AHP weights:", {c: round(v, 3) for c, v in w.items()})
    print(f"lambda_max {lam:.3f}, CI {ci:.4f}, CR {cr:.3f} (< 0.10 is consistent)")
    print("totals:", {k: round(v, 2) for k, v in t.items()}, "->", rank[0])
    print("P(first) with shaken weights:", {k: round(v, 3) for k, v in p1.items()})
    print("winner changes with the supply weight at:", switch)
    print("winner changes with the cost weight at:", switch_cost)
    print(f"{len(IFACES)} interfaces between {n_pairs} pairs of "
          f"{len(SUBS)} subsystems ({out['possible_pairs']} possible)")
    print("connections:", deg)


if __name__ == "__main__":
    main()
