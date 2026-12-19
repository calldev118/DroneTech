"""Super-loop, cooperative scheduler or RTOS? One CPU, three ways (Section 16.2).

    python3 labs/ch16/sched/sched_sim.py

A step-by-step simulation (1 us steps) of four of RD-1's jobs on one CPU:
    rate 1 ms / 120 us, att 4 ms / 150 us, nav 20 ms / 1,500 us,
    telem 100 ms / 3,000 us
run three ways:
  superloop    one loop waits for the 1 ms tick, then calls every job that is
               due, in order, each to the end (no job can be interrupted);
  cooperative  the rate job runs first at each tick; another job starts only
               if its time budget fits before the next tick (ArduPilot's
               AP_Scheduler and Betaflight work like this), else it waits;
               nav and telem are cut into slices of 750 us so that they can
               ever fit (a 1,500 us job never fits in a 1 ms frame);
  rtos         fixed-priority preemption (FreeRTOS): a more urgent job takes
               the CPU at once.
Prints the rate loop's start delay and missed loops; writes results/
sched_compare.csv and the timelines (sched_<policy>.csv) for Figure 16.x.
"""
import csv
from pathlib import Path

RES = Path(__file__).resolve().parents[1] / "results"
SIM_US = 200_000
TASKS = [  # name, period us, cost us, priority (higher = more urgent)
    ("rate", 1000, 120, 4),
    ("att", 4000, 150, 3),
    ("nav", 20000, 1500, 2),
    ("telem", 100000, 3000, 1),
]


def simulate(policy):
    tasks = [dict(name=n, T=T, C=C, prio=p) for n, T, C, p in TASKS]
    if policy == "cooperative":                     # cut into 750 us slices
        tasks[2].update(C=750, slices=2)
        tasks[3].update(C=750, slices=4)
    ready = []                                      # [task index, remaining, release]
    seg, cur, seg_start = [], None, 0
    starts = {t["name"]: [] for t in tasks}
    missed = 0
    slice_left = 0
    for now in range(SIM_US):
        for i, t in enumerate(tasks):               # releases
            if now % t["T"] == 0:
                if policy == "superloop" and any(j[0] == i for j in ready):
                    if t["name"] == "rate":
                        missed += 1                 # previous loop still pending
                    continue
                if t["name"] == "rate" and any(j[0] == 0 for j in ready):
                    missed += 1
                    continue
                if t.get("slices"):
                    for s in range(t["slices"]):
                        ready.append([i, t["C"], now, s])
                else:
                    ready.append([i, t["C"], now, 0])
        # choose a job
        if policy == "rtos":
            job = max(ready, key=lambda j: (tasks[j[0]]["prio"], -j[2])) if ready else None
        else:                                       # run to completion
            if cur is not None and cur in ready:
                job = cur
            elif not ready:
                job = None
            elif policy == "superloop":
                tick = now - now % 1000             # jobs run only after the tick
                due = [j for j in ready if j[2] <= tick]
                job = min(due, key=lambda j: (j[2], j[0])) if due else None
            else:                                   # cooperative: fits before next tick?
                rate = [j for j in ready if j[0] == 0]
                if rate:
                    job = rate[0]
                else:
                    left = 1000 - now % 1000
                    fits = [j for j in ready if j[1] <= left - 20]   # 20 us margin
                    job = max(fits, key=lambda j: (tasks[j[0]]["prio"], -j[2])) if fits else None
        if job is not cur:
            if cur is not None or seg_start < now:
                seg.append((tasks[cur[0]]["name"] if cur else "idle", seg_start, now))
            seg_start = now
            if job is not None and job[1] == tasks[job[0]]["C"]:
                starts[tasks[job[0]]["name"]].append(now - job[2])
            cur = job
        if job is not None:
            job[1] -= 1
            if job[1] == 0:
                ready.remove(job)
    seg.append((tasks[cur[0]]["name"] if cur else "idle", seg_start, SIM_US))
    return seg, starts, missed


def main():
    rows = []
    for policy in ("superloop", "cooperative", "rtos"):
        seg, starts, missed = simulate(policy)
        merged = []
        for name, a, b in seg:                      # join neighbours of one task
            if merged and merged[-1][0] == name and merged[-1][2] == a:
                merged[-1] = (name, merged[-1][1], b)
            elif b > a:
                merged.append((name, a, b))
        with open(RES / f"sched_{policy}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["task", "start_us", "end_us"])
            w.writerows(merged)
        r = starts["rate"]
        busy = {n: sum(b - a for t, a, b in merged if t == n) for n in ("nav", "telem")}
        print(f"{policy:12s} rate start delay avg {sum(r) / len(r):6.1f} us, "
              f"max {max(r):5d} us, missed {missed}; CPU time nav {busy['nav']} us, "
              f"telem {busy['telem']} us")
        rows.append((policy, f"{sum(r) / len(r):.1f}", max(r), missed, busy["nav"],
                     busy["telem"]))
    with open(RES / "sched_compare.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["policy", "rate_delay_avg_us", "rate_delay_max_us", "rate_missed",
                    "nav_cpu_us", "telem_cpu_us"])
        w.writerows(rows)


if __name__ == "__main__":
    main()
