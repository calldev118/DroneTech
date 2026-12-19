"""Lab 43.5: making RD-2P on a line: assembly, end-of-line test and yield.

Part 1, design for assembly. Boothroyd and Dewhurst's index compares an assembly
with the ideal: E = 3 Nmin / (total handling and insertion time), where Nmin is the
theoretical minimum number of parts (a part must be separate only if it moves, must
be another material, or must come apart for service) and 3 s is the ideal time
for one part. RD-2's arm (version 3, R53) is compared with a redesign.

Part 2, line balancing. RD-2P's 23 assembly and test tasks (times ASSUMED, from
Chapter 39's build) with their order. Demand sets the takt time, the time between
finished drones; the ranked positional weight (RPW) rule packs tasks into stations
without breaking the order. Efficiency is the work over (stations x takt).

Part 3, yield. First-pass yield (FPY) at each check, rolled throughput yield
(RTY, their product), and the rework it causes.

Part 4, a simulated month. Each station's time varies (lognormal, ASSUMED 15 %);
units that fail the end-of-line test go to a rework bench and are tested again.
The simulation gives output per day, flow time and work in progress (WIP), and
checks Little's law (WIP = throughput x flow time).

    tools/venv/bin/python labs/ch43/line.py

Writes results/line.json.
"""
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# ---- Part 1: design for assembly (times in seconds: handling + insertion) -----
ARM_V3 = [("arm tube", 1, 4.0, True), ("motor mount, printed", 1, 3.5, False),
          ("bonding pin", 2, 6.0, False), ("adhesive bead", 1, 12.0, False),
          ("motor", 1, 4.0, True), ("motor screw M3", 4, 8.0, False),
          ("clamp half", 2, 4.5, False), ("clamp screw M3", 2, 8.0, False),
          ("washer", 2, 5.5, False), ("XT30 plug (solder)", 1, 45.0, False),
          ("heat-shrink", 2, 6.0, False)]
ARM_V4 = [("arm with moulded mount", 1, 4.0, True), ("motor", 1, 4.0, True),
          ("motor screw M3", 4, 8.0, False), ("quick-release clamp", 1, 5.0,
                                              False),
          ("crimped motor plug", 1, 6.0, False)]


def dfa(parts):
    n = sum(q for _, q, _, _ in parts)
    nmin = sum(q for _, q, _, need in parts if need)
    t = sum(q * s for _, q, s, _ in parts)
    return dict(parts=n, nmin=nmin, time=t, index=round(3 * nmin / t, 4))


# ---- Part 2: tasks (id, what, seconds, predecessors) -------------------------
TASKS = [
    ("A1", "Kit check, serial label on the bottom plate", 120, []),
    ("A2", "Heat-set inserts into 4 motor mounts", 240, []),
    ("A3", "Motors on mounts, 16 screws, thread-locker", 480, ["A2"]),
    ("A4", "Mounts bonded and pinned to arms (cure in a jig)", 360, ["A3"]),
    ("A5", "ESC to motor leads, solder and heat-shrink, x4", 720, ["A4"]),
    ("A6", "Arms into clamps, torque stripes", 300, ["A1", "A5"]),
    ("A7", "PDB fitted, ESC and battery leads soldered", 600, ["A6"]),
    ("A8", "PM02 and BEC 2 fitted and wired", 300, ["A7"]),
    ("A9", "Landing legs fitted", 180, ["A1"]),
    ("A10", "FC on its isolator, harness plugged", 420, ["A8"]),
    ("A11", "GNSS mast, GNSS and compass cable", 240, ["A10"]),
    ("A12", "Receiver and telemetry radio, antennas at 90 deg", 300, ["A10"]),
    ("A13", "Rangefinder fitted", 120, ["A9", "A10"]),
    ("A14", "Pi 5, cooler and converter, TELEM2 cable", 300, ["A10"]),
    ("A15", "Pod mount, ZT6 and its cables", 360, ["A9", "A14"]),
    ("A16", "Top plate, ties, workmanship inspection (R60)", 420,
     ["A11", "A12", "A13", "A15"]),
    ("T1", "Signed firmware and parameter file loaded (R284)", 300, ["A16"]),
    ("T2", "Sensor checks and compass calibration on a jig", 600, ["T1"]),
    ("T3", "Motor test: order, direction, current (props off)", 300, ["T2"]),
    ("T4", "RC bind, failsafe and telemetry checks", 240, ["T2"]),
    ("T5", "Tethered hover in a cage: VIBE, current, logs", 600, ["T3", "T4"]),
    ("T6", "Serials, firmware hash and results to the database", 180, ["T5"]),
    ("P1", "Propellers, spare arm, manuals; packed", 240, ["T6"]),
]
SHIFT_S = 7.5 * 3600            # one shift a day
DEMAND = 20                     # drones a day (ASSUMED, large orders)


def successors(tasks=TASKS):
    succ = {t[0]: set() for t in tasks}
    for tid, _, _, pre in tasks:
        for p in pre:
            succ[p].add(tid)
    # transitive closure
    full = {}

    def walk(t):
        if t not in full:
            s = set()
            for x in succ[t]:
                s |= {x} | walk(x)
            full[t] = s
        return full[t]
    for t in succ:
        walk(t)
    return full


def rpw_balance(takt, tasks=TASKS):
    """Ranked positional weight: heaviest first into the first station it fits."""
    time = {t[0]: t[2] for t in tasks}
    pre = {t[0]: set(t[3]) for t in tasks}
    succ = successors(tasks)
    rpw = {t: time[t] + sum(time[s] for s in succ[t]) for t in time}
    order = sorted(time, key=lambda t: -rpw[t])
    stations, where = [], {}
    for t in order:
        # earliest station allowed by the predecessors
        k = max((where[p] for p in pre[t]), default=0)
        while True:
            if k == len(stations):
                stations.append([])
            load = sum(time[x] for x in stations[k])
            if load + time[t] <= takt:
                stations[k].append(t)
                where[t] = k
                break
            k += 1
    loads = [sum(time[x] for x in s) for s in stations]
    work = sum(time.values())
    eff = work / (len(stations) * takt)
    si = math.sqrt(sum((max(loads) - x) ** 2 for x in loads))
    return dict(takt=takt, stations=stations, loads=loads, n=len(stations),
                nmin=math.ceil(work / takt), work=work, eff=round(eff, 4),
                delay=round(1 - eff, 4), smooth=round(si, 1),
                rpw={t: rpw[t] for t in order[:5]})


# ---- Part 3: yield -------------------------------------------------------------
FPY = dict(A16=0.97, T2=0.97, T3=0.98, T4=0.99, T5=0.95)   # ASSUMED
REWORK_S = 1800                 # mean rework + retest time for a failed unit


def rty(fpy=FPY):
    return float(np.prod(list(fpy.values())))


# ---- Part 4: simulation -----------------------------------------------------------
def simulate(bal, days=20, cv=0.15, seed=43):
    rng = np.random.default_rng(seed)
    takt, loads = bal["takt"], np.array(bal["loads"], float)
    n_units = int(days * SHIFT_S / takt)
    sigma = math.sqrt(math.log(1 + cv ** 2))
    s = loads[None, :] * rng.lognormal(-sigma ** 2 / 2, sigma,
                                       (n_units, len(loads)))
    arrive = np.arange(n_units) * takt
    d = np.zeros_like(s)
    for k in range(n_units):
        for i in range(len(loads)):
            start = max(arrive[k] if i == 0 else d[k, i - 1],
                        d[k - 1, i] if k else 0.0)
            d[k, i] = start + s[k, i]
    done = d[:, -1]
    passed = rng.random(n_units) < rty()
    # failed units: rework bench (one technician, first come first served)
    bench, finish = 0.0, done.copy()
    for k in np.argsort(done):
        if not passed[k]:
            t = max(bench, done[k]) + REWORK_S * rng.lognormal(-0.125, 0.5)
            bench = t
            finish[k] = t
    horizon = days * SHIFT_S
    ok = finish <= horizon
    flow = finish[ok] - arrive[ok]
    thr = ok.sum() / horizon                         # units per second
    # time-average WIP from the arrivals and finishes inside the horizon
    grid = np.linspace(0, horizon, 4001)
    wip = [(np.sum(arrive <= g) - np.sum(finish <= g)) for g in grid]
    util = (s.sum(axis=0) / (done.max())).round(3)
    return dict(units_started=n_units, units_done=int(ok.sum()),
                first_pass=int(passed[ok].sum()),
                per_day=round(ok.sum() / days, 2), flow_min=round(flow.mean() / 60, 1),
                wip=round(float(np.mean(wip)), 2),
                little=round(thr * flow.mean(), 2),
                util=util.tolist(), max_wait_bench_h=round(
                    float(max(finish - done) / 3600), 2))


def main():
    out = dict(dfa_v3=dfa(ARM_V3), dfa_v4=dfa(ARM_V4))
    takt = SHIFT_S / DEMAND
    bal = rpw_balance(takt)
    out["balance"] = bal
    out["balance_10"] = rpw_balance(SHIFT_S / 10)
    out["test_time_s"] = sum(t[2] for t in TASKS if t[0].startswith("T"))
    out["assembly_time_s"] = sum(t[2] for t in TASKS if t[0][0] in "AP")
    out["fpy"] = FPY
    out["rty"] = round(rty(), 4)
    out["fail_per_day"] = round(DEMAND * (1 - rty()), 2)
    out["sim"] = simulate(bal)
    out["sim_cv30"] = simulate(bal, cv=0.30)
    out["tasks"] = TASKS
    RES.mkdir(exist_ok=True)
    (RES / "line.json").write_text(json.dumps(out, indent=1))
    print("DFA arm v3:", out["dfa_v3"], "| v4:", out["dfa_v4"])
    print(f"takt {takt:.0f} s for {DEMAND} a day; work {bal['work']} s "
          f"(assembly {out['assembly_time_s']}, test {out['test_time_s']})")
    print("stations:", bal["n"], "(minimum", bal["nmin"], ") loads", bal["loads"],
          "eff", bal["eff"], "smoothness", bal["smooth"])
    for i, st in enumerate(bal["stations"]):
        print(f"  S{i + 1}: {st}")
    print("10 a day:", out["balance_10"]["n"], "stations, eff",
          out["balance_10"]["eff"])
    print("RTY", out["rty"], "failures a day", out["fail_per_day"])
    print("sim:", out["sim"])
    print("sim, cv 30 %:", out["sim_cv30"])


if __name__ == "__main__":
    main()
