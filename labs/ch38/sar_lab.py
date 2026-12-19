"""Lab 38.5: searching for a missing person with RD-2's thermal camera, by search theory.

Run:  tools/venv/bin/python labs/ch38/sar_lab.py        (about 30 s)

The search: a person missing at night in 1 km x 1 km of scrub and scattered trees.
RD-2 flies the ZT6 thermal camera (Chapter 35) at 60 m: GSD 5.5 cm, a footprint 35 m
across the track, so a person (about 0.5 m across, ASSUMED) is 9 pixels wide, enough for
Chapter 33's detector run at its 98 % recall point with a person checking every alarm.
1. Sweep width: the lateral range curve (chance of detection against distance from the
   track) and its area, the effective sweep width W (Koopman, 1946).
2. Coverage and POD: parallel tracks S apart give coverage C = W/S. A perfect sensor
   finds the person with POD = C; real searches sit near Koopman's random-search law,
   POD = 1 - exp(-C). Monte Carlo checks both.
3. Canopy: someone under thick trees cannot be seen from above at any spacing: the
   chance that the person is visible caps the POD (0.7 here, ASSUMED).
4. Where to fly: two regions, a 200 m strip along a footpath with 60 % of the chance of
   holding the person and the rest of the area with 40 % (ASSUMED, as a search manager
   sets them). With one hour of flying, how much effort goes to each region? The best
   split equalises the rate at which effort buys probability (Koopman, Stone).
Writes results/sar.json and results/sar.npz (Worked examples 38.12, 38.13; Table 38.3, Figure 38.10).
"""

import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch35"))
import payload as P  # noqa: E402

OUT = HERE / "results"
H = 60.0                                  # m above ground
V = 8.0                                   # m/s along the track (smear 1.5 px, ASSUMED ok
#                                           for a detector looking for a warm blob)
PERSON = 0.5                              # m across (ASSUMED)
P_CENTRE = 0.90                           # chance per pass near the centre of the frame
VISIBLE = 0.70                            # chance the person is not hidden by canopy
AREA = 1000.0                             # m, side of the search area
T_BATT = 18.0 * 60                        # s of search per pack (RD-2, R3)
T_HOUR = 3600.0


def footprint():
    return P.footprint(H, P.TH_W)         # across the track (640 px side)


def lateral_range(x):
    """Chance of detecting a visible person whose closest point of approach is x metres
    from the track, for one pass. Inside the central 80 % of the footprint: P_CENTRE;
    falling to zero at the frame's edge, where the person is cut by the border and seen in
    fewer frames (ASSUMED shape)."""
    half = footprint() / 2
    x = np.abs(x)
    inner = 0.8 * half
    p = np.where(x <= inner, P_CENTRE, P_CENTRE * np.clip((half - x) / (half - inner), 0, 1))
    return p


def sweep_width():
    x = np.linspace(-60, 60, 24_001)
    return float(np.trapezoid(lateral_range(x), x))


def pod_parallel(S, n=200_000, seed=1):
    """Monte Carlo: person uniform across a band, tracks S apart; one pass per track; a
    person may be seen from two neighbouring tracks (independent chances)."""
    rng = np.random.default_rng(seed)
    x = rng.uniform(0, S, n)                             # position between two tracks
    miss = np.ones(n)
    for k in range(-3, 4):
        miss *= 1 - lateral_range(x - k * S)
    return float(1 - miss.mean())


def pod_random(C):
    return 1 - math.exp(-C)


def track_time(area_m2, S):
    """Seconds to fly parallel tracks S apart over a square of area_m2 (turns included:
    10 s each, ASSUMED)."""
    side = math.sqrt(area_m2)
    n = max(math.ceil(side / S), 1)
    return n * side / V + (n - 1) * 10.0


def allocate(t_total, regions, W):
    """Split search time between regions to maximise sum POA_i * POD_i with the random-
    search law: POD_i = 1 - exp(-W v t_i / A_i). Optimum: POA_i (W v / A_i) e^(-C_i) equal
    in every region that gets time (the marginal gain is the same everywhere)."""
    rate = [r["poa"] * W * V / r["area"] for r in regions]

    def times(lam):
        return [max(0.0, math.log(k / lam)) * r["area"] / (W * V) if k > lam else 0.0
                for k, r in zip(rate, regions)]
    lam = brentq(lambda L: sum(times(L)) - t_total, 1e-12, max(rate))
    t = times(lam)
    pod = [1 - math.exp(-W * V * ti / r["area"]) for ti, r in zip(t, regions)]
    pos = sum(r["poa"] * p for r, p in zip(regions, pod)) * VISIBLE
    return dict(times_min=[round(x / 60, 1) for x in t], pod=[round(p, 3) for p in pod],
                pos=round(pos, 3))


def even(t_total, regions, W):
    a = sum(r["area"] for r in regions)
    C = W * V * t_total / a
    pod = 1 - math.exp(-C)
    return dict(pod=round(pod, 3), pos=round(pod * VISIBLE, 3))


def main():
    OUT.mkdir(exist_ok=True)
    W = sweep_width()
    fp = footprint()
    spacings = [10, 15, 20, 25, 30, 35, 40, 50, 60, 80]
    rows = []
    for S in spacings:
        C = W / S
        t = track_time(AREA * AREA, S)
        rows.append(dict(S=S, C=round(C, 3), pod_mc=round(pod_parallel(S), 3),
                         pod_random=round(pod_random(C), 3), pod_ideal=round(min(C, 1), 3),
                         hours=round(t / 3600, 2), packs=math.ceil(t / T_BATT),
                         pos=round(VISIBLE * pod_parallel(S), 3)))
    regions = [dict(name="footpath strip", area=200.0 * AREA, poa=0.6),
               dict(name="rest of the area", area=800.0 * AREA, poa=0.4)]
    alloc = {f"{h} h": allocate(h * T_HOUR, regions, W) for h in (0.5, 1, 2, 4)}
    evens = {f"{h} h": even(h * T_HOUR, regions, W) for h in (0.5, 1, 2, 4)}
    res = dict(height=H, speed=V, gsd_cm=round(P.gsd(H) * 100, 2), footprint_m=round(fp, 1),
               person_px=round(PERSON / P.gsd(H), 1),
               smear_px=round(V * P.TH_TAU / P.gsd(H), 2), sweep_width=round(W, 1),
               sweep_rate_km2_h=round(W * V * 3600 / 1e6, 3), spacing=rows,
               regions=[{k: v for k, v in r.items()} for r in regions],
               allocate=alloc, even=evens)
    (OUT / "sar.json").write_text(json.dumps(res, indent=1))
    x = np.linspace(-25, 25, 501)
    Cs = np.linspace(0, 3, 61)
    np.savez_compressed(OUT / "sar.npz", x=x, lr=lateral_range(x), Cs=Cs,
                        pod_rand=1 - np.exp(-Cs), pod_ideal=np.minimum(Cs, 1),
                        S=np.array([r["S"] for r in rows]),
                        C=np.array([r["C"] for r in rows]),
                        pod_mc=np.array([r["pod_mc"] for r in rows]))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
