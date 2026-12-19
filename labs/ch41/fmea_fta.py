"""Lab 41.2: FMEA and a fault tree for RD-2's "loss of control in flight".

Part 1 (FMEA). Twelve failure modes of RD-2, each scored 1-10 for severity S, occurrence
O and detection D (10 = cannot be detected before it acts), with the risk priority
number RPN = S x O x D, before and after the actions taken in the design log.

Part 2 (fault tree). The top event "loss of control in flight" built from the failures
that cause it. Every basic event has a rate per flight hour (ASSUMED, of the order seen in
small-drone fleets; replace them with RD-2's own FRACAS data, Lab 41.5) or, for a human
act or a configuration slip, a probability per flight. The script finds the minimal cut
sets (MOCUS), computes the top event's probability per 30-minute flight exactly and two
ways approximately, ranks the basic events by importance, and repeats it for a hexacopter
(PPNNPN, R140) that survives any one propulsion failure if the failure is detected and the
mixer reconfigures (coverage c, ASSUMED 0.95). A Monte Carlo run of the same tree, with
every rate multiplied by 100 so that failures are common enough to count, checks the
arithmetic.

    tools/venv/bin/python labs/ch41/fmea_fta.py

Writes results/fmea_fta.json.
"""
import itertools
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
T_FLIGHT = 0.5                                   # h

# ------------------------------------------------------------------ part 1: FMEA
FMEA = [
    # item, failure mode, effect, S, O, D, action (design log), O', D'
    ("Motor", "bearing seizes", "quad falls (R116)", 10, 3, 6,
     "R276 bearing feel and current trend; parachute (Ch 41)", 2, 3),
    ("ESC", "desync or burn-out", "quad falls", 10, 3, 8,
     "R140 ESC rpm logged; R74 thermal limits", 2, 4),
    ("Propeller", "crack, blade loss", "quad falls", 10, 3, 5,
     "R139 inspect before each flight; R29 rated props", 2, 2),
    ("Battery", "cell fails, voltage collapses", "power loss, falls", 10, 2, 5,
     "R276 resistance trend, retire at 1.5 x new", 1, 3),
    ("Main lead", "XT60 pulls out", "power loss, falls", 10, 2, 7,
     "strain relief, tug test in the checklist", 1, 3),
    ("5 V supply", "BEC fails", "FC browns out", 9, 3, 6,
     "R56 two supplies (POWER1, POWER2)", 3, 4),
    ("IMU", "clips or fails", "attitude wrong", 9, 3, 4,
     "R142 two IMUs of different makes, R270 VIBE check", 2, 3),
    ("GNSS", "spoofed or jammed", "fly-away", 8, 4, 7,
     "R174 second receiver, R179 alarms", 3, 4),
    ("Compass", "interference from power leads", "toilet-bowling, fly-away", 7, 4, 5,
     "compassmot (R148), R270 interference < 30 %", 2, 3),
    ("Radio", "link lost", "failsafe return", 5, 6, 2,
     "R91/R145 failsafe; FS_OPTIONS 26 (Ch 41)", 6, 2),
    ("Parameters", "wrong value loaded", "anything", 8, 3, 6,
     "R143 read-back, R17 SITL baseline before flight", 2, 2),
    ("Arm", "fatigue crack", "motor tilts, falls", 10, 1, 6,
     "R276 tap test after hard landings", 1, 4),
]


def fmea():
    rows = []
    for item, mode, eff, s, o, d, act, o2, d2 in FMEA:
        rows.append(dict(item=item, mode=mode, effect=eff, S=s, O=o, D=d, RPN=s * o * d,
                         action=act, O2=o2, D2=d2, RPN2=s * o2 * d2))
    by_rpn = [r["item"] for r in sorted(rows, key=lambda r: -r["RPN"])]
    by_s = [r["item"] for r in sorted(rows, key=lambda r: (-r["S"], -r["O"]))]
    return rows, by_rpn, by_s


# ------------------------------------------------------------------ part 2: fault tree
RATE = dict(MOT=2e-5, ESC=3e-5, PROP=2e-5,               # per propulsion unit, per hour
            BATT=1e-5, XT=5e-6, PM=5e-5, BEC2=5e-5,
            IMU1=3e-5, IMU2=3e-5, FCPU=1e-5, SW=1e-5, ARM=5e-6, POS=2e-4, RCLOSS=5e-4)
BETA = dict(CCF5V=("PM", 0.05), CCFIMU=("IMU1", 0.10))   # common cause: beta x rate
PROB = dict(PILOT=0.1, FSCFG=1e-3, NC=0.05)              # per flight / per demand


def tree(n_rotors=4, tolerant=False):
    """Gates: name -> (type, [inputs]). Types: OR, AND, ('K', k) for k-of-n."""
    units = []
    g = {}
    for i in range(1, n_rotors + 1):
        g[f"U{i}"] = ("OR", [f"MOT{i}", f"ESC{i}", f"PROP{i}"])
        units.append(f"U{i}")
    if tolerant:                                  # two failures, or one not covered
        g["PROPULSION"] = ("OR", ["TWO_UNITS", "UNCOVERED"])
        g["TWO_UNITS"] = (("K", 2), units)
        g["UNCOVERED"] = ("AND", ["ANY_UNIT", "NC"])
        g["ANY_UNIT"] = ("OR", list(units))
    else:
        g["PROPULSION"] = ("OR", units)
    g.update(
        TOP=("OR", ["PROPULSION", "POWER", "AVIONICS", "ARM", "SW", "NAV", "LINK"]),
        POWER=("OR", ["BATT", "XT", "SUPPLY5V"]),
        SUPPLY5V=("OR", ["BOTH5V", "CCF5V"]), BOTH5V=("AND", ["PM", "BEC2"]),
        AVIONICS=("OR", ["FCPU", "IMUS"]),
        IMUS=("OR", ["BOTHIMU", "CCFIMU"]), BOTHIMU=("AND", ["IMU1", "IMU2"]),
        NAV=("AND", ["POS", "PILOT"]), LINK=("AND", ["RCLOSS", "FSCFG"]))
    return g


def q_basic(name, scale=1.0):
    """Probability that a basic event happens in one flight."""
    base = name.rstrip("0123456789") if name[:3] in ("MOT", "ESC") or name.startswith(
        "PROP") else name
    if name in PROB:
        return min(1.0, PROB[name] * (scale if name != "NC" else 1.0))
    if name in BETA:
        src, beta = BETA[name]
        lam = beta * RATE[src]
    else:
        lam = RATE[base]
    return 1.0 - math.exp(-lam * scale * T_FLIGHT)


def basics(g):
    ins = {x for _, (_, xs) in g.items() for x in xs}
    return sorted(ins - set(g))


def mocus(g, top="TOP"):
    """Minimal cut sets by MOCUS: replace OR gates by rows, AND gates by columns."""
    rows = [[top]]
    while True:
        done = True
        new = []
        for row in rows:
            gate = next((x for x in row if x in g), None)
            if gate is None:
                new.append(row)
                continue
            done = False
            typ, xs = g[gate]
            rest = [x for x in row if x != gate]
            if typ == "OR":
                new += [rest + [x] for x in xs]
            elif typ == "AND":
                new.append(rest + list(xs))
            else:                                 # k-of-n: every combination of k
                new += [rest + list(c) for c in itertools.combinations(xs, typ[1])]
        rows = new
        if done:
            break
    # by size, then by name: a set's own order changes from run to run (hash seeds)
    sets = sorted({frozenset(r) for r in rows}, key=lambda c: (len(c), sorted(c)))
    minimal = []
    for s in sets:
        if not any(m <= s for m in minimal):
            minimal.append(s)
    return minimal


def p_gate(g, name, q, fixed):
    """Exact probability, bottom-up; valid because the only event that appears under
    more than one gate (NC is not one; the unit events are) is handled by conditioning
    in p_top."""
    if name in fixed:
        return fixed[name]
    if name not in g:
        return q[name]
    typ, xs = g[name]
    ps = [p_gate(g, x, q, fixed) for x in xs]
    if typ == "OR":
        return 1.0 - math.prod(1.0 - p for p in ps)
    if typ == "AND":
        return math.prod(ps)
    k = typ[1]                                    # k-of-n with unequal p: polynomial
    dist = np.zeros(len(ps) + 1)
    dist[0] = 1.0
    for p in ps:
        dist[1:] = dist[1:] * (1 - p) + dist[:-1] * p
        dist[0] *= (1 - p)
    return float(dist[k:].sum())


def p_top(g, q, fixed=None):
    """Exact top probability. In the tolerant tree the unit gates U1..U6 appear twice
    (under TWO_UNITS and ANY_UNIT), so condition on the number of failed units."""
    fixed = dict(fixed or {})
    if "ANY_UNIT" not in g:
        return p_gate(g, "TOP", q, fixed)
    units = g["ANY_UNIT"][1]
    pu = [p_gate(g, u, q, fixed) for u in units]
    total = 0.0
    for state in itertools.product((0, 1), repeat=len(units)):
        w = math.prod(p if s else 1 - p for p, s in zip(pu, state))
        f = dict(fixed, **{u: float(s) for u, s in zip(units, state)})
        f["TWO_UNITS"] = float(sum(state) >= 2)
        f["ANY_UNIT"] = float(sum(state) >= 1)
        total += w * p_gate(g, "TOP", q, f)
    return total


def monte_carlo(g, scale, n=400_000, seed=41):
    rng = np.random.default_rng(seed)
    b = basics(g)
    hit = {x: rng.random(n) < q_basic(x, scale) for x in b}

    def ev(name):
        if name in hit:
            return hit[name]
        typ, xs = g[name]
        arr = [ev(x) for x in xs]
        if typ == "OR":
            return np.logical_or.reduce(arr)
        if typ == "AND":
            return np.logical_and.reduce(arr)
        return np.sum(arr, axis=0) >= typ[1]
    return float(ev("TOP").mean())


def analyse(g):
    b = basics(g)
    q = {x: q_basic(x) for x in b}
    mcs = mocus(g)
    pm = [math.prod(q[x] for x in s) for s in mcs]
    exact = p_top(g, q)
    rare = sum(pm)
    mcub = 1 - math.prod(1 - p for p in pm)
    imp = {}
    for x in b:
        p1 = p_top(g, q, {x: 1.0})
        p0 = p_top(g, q, {x: 0.0})
        fv = sum(p for s, p in zip(mcs, pm) if x in s) / rare
        imp[x] = dict(FV=fv, birnbaum=p1 - p0, RAW=p1 / exact,
                      RRW=exact / p0 if p0 > 0 else math.inf)
    groups = {}
    for x, v in imp.items():
        k = x.rstrip("0123456789") if x[:3] in ("MOT", "ESC") or x.startswith("PROP") \
            or x.startswith("U") else x
        groups[k] = groups.get(k, 0.0) + v["FV"]
    by_order = {}
    for s, p in zip(mcs, pm):
        by_order.setdefault(len(s), [0, 0.0])
        by_order[len(s)][0] += 1
        by_order[len(s)][1] += p
    scale = 100.0
    qs = {x: q_basic(x, scale) for x in b}
    return dict(n_basic=len(b), n_mcs=len(mcs), exact=exact, rare=rare, mcub=mcub,
                per_hour=exact / T_FLIGHT, flights_per_loss=1 / exact,
                by_order={str(k): dict(count=v[0], p=v[1]) for k, v in by_order.items()},
                top_mcs=[dict(set=sorted(s), p=p) for p, s in
                         sorted(zip(pm, mcs), key=lambda t: -t[0])[:8]],
                importance=dict(sorted(imp.items(), key=lambda t: -t[1]["FV"])[:10]),
                groups=dict(sorted(groups.items(), key=lambda t: -t[1])),
                mc_check=dict(scale=scale, exact=p_top(g, qs),
                              monte_carlo=monte_carlo(g, scale)))


def main():
    rows, by_rpn, by_s = fmea()
    quad = analyse(tree(4))
    hexa = analyse(tree(6, tolerant=True))
    # what coverage would the hexa need to beat the quad by ten times?
    cov = {}
    for c in (0.0, 0.5, 0.9, 0.95, 0.99, 1.0):
        PROB["NC"] = 1 - c
        g = tree(6, tolerant=True)
        cov[str(c)] = p_top(g, {x: q_basic(x) for x in basics(g)})
    PROB["NC"] = 0.05
    out = dict(fmea=rows, rank_rpn=by_rpn, rank_severity=by_s, quad=quad, hexa=hexa,
               hexa_coverage=cov, t_flight_h=T_FLIGHT)
    RES.mkdir(exist_ok=True)
    (RES / "fmea_fta.json").write_text(json.dumps(out, indent=1, default=float))
    for k in ("quad", "hexa"):
        r = out[k]
        print(k, r["n_basic"], r["n_mcs"], f"{r['exact']:.4e} {r['rare']:.4e} "
              f"{r['mcub']:.4e}", f"1 in {r['flights_per_loss']:.0f}", r["by_order"],
              r["mc_check"])
        print("  ", [(x, round(v["FV"], 3), round(v["RAW"], 1)) for x, v in
                     list(r["importance"].items())[:6]])
    print(cov)
    print(by_rpn)
    print(by_s)


if __name__ == "__main__":
    main()
