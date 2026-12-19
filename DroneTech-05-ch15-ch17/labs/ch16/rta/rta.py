"""Will RD-1's tasks meet their deadlines? Rate-monotonic analysis (Section 16.1).

    python3 labs/ch16/rta/rta.py

Reads the task set and the Renode measurements of Lab 16.1 (results/
flight_tasks.csv, flight_trace.csv). From the trace it measures each task's
execution time C (time actually running, per job). Then:
  1. utilisation U = sum C/T and the Liu & Layland bound n(2^(1/n) - 1);
  2. response-time analysis, the exact test for fixed priorities:
        R = C + B + sum over higher-priority tasks j of ceil(R / T_j) * C_j
     iterated until R stops changing (B = longest blocking by a lower task
     holding a mutex the task needs);
  3. compares the worst case R with the largest response measured;
  4. what-ifs: a 4 kHz and 8 kHz rate loop, and telemetry given top priority.
Writes results/rta.csv.
"""
import csv
import math
from pathlib import Path

RES = Path(__file__).resolve().parents[1] / "results"
ISR_US = 3.0          # SysTick + TIM2 interrupt work per millisecond (assumed)


def load():
    tasks = list(csv.DictReader(open(RES / "flight_tasks.csv")))
    for t in tasks:
        for k in ("prio", "period_ms", "work_us", "runs", "late"):
            t[k] = int(t[k])
        for k in ("r_avg_us", "r_max_us", "s_max_us", "cpu_pct"):
            t[k] = float(t[k])
    ev = [(float(r["t_us"]), int(r["kind"]), int(r["task"])) for r in
          csv.DictReader(open(RES / "flight_trace.csv"))]
    return tasks, ev


def exec_times(ev, n_tasks=8):
    """Running time of each job: sum of the slices between its switches-in."""
    running, since = None, None
    acc = [0.0] * n_tasks
    jobs = [[] for _ in range(n_tasks)]
    for t, kind, task in sorted(ev):
        if kind == 0:                                   # task switched in
            if running is not None:
                acc[running] += t - since
            running, since = task, t
        elif kind == 2 and task == running:             # job ended
            acc[task] += t - since
            since = t
            jobs[task].append(acc[task])
            acc[task] = 0.0
    return jobs


def rta(tasks, C, B):
    """Worst-case response of each task, highest priority first."""
    order = sorted(range(len(tasks)), key=lambda i: -tasks[i]["prio"])
    R = {}
    for k, i in enumerate(order):
        T = tasks[i]["period_ms"] * 1000.0
        hp = order[:k]
        r = C[i] + B[i]
        for _ in range(100):
            isr = math.ceil(r / 1000.0) * ISR_US
            new = C[i] + B[i] + isr + sum(math.ceil(r / (tasks[j]["period_ms"] * 1000.0))
                                          * C[j] for j in hp)
            if new == r or new > 10 * T:
                break
            r = new
        R[i] = r
    return R


def main():
    tasks, ev = load()
    jobs = exec_times(ev)
    names = [t["task"] for t in tasks]
    C = []
    print("task     T ms  budget  C max measured (trace)")
    for i, t in enumerate(tasks):
        js = jobs[i + 1]
        c = max(js) if js else t["work_us"]
        C.append(c)
        print(f"{t['task']:8s}{t['period_ms']:5d} {t['work_us']:7d} {c:9.1f} us ({len(js)} jobs)")
    n = len(tasks)
    U = sum(C[i] / (tasks[i]["period_ms"] * 1000.0) for i in range(n)) + ISR_US / 1000.0
    bound = n * (2 ** (1 / n) - 1)
    print(f"\nU = {U:.3f} (with interrupts), Liu-Layland bound for {n} tasks = {bound:.3f}")
    # blocking: nav needs SPI2, held by logger for one 256-byte page at a time
    B = [0.0] * n
    page_hold = tasks[names.index("logger")]["work_us"] / 4 + 5.0
    B[names.index("nav")] = page_hold
    R = rta(tasks, C, B)
    rows = []
    print("\ntask     B us   R worst (RTA)  R max measured  deadline  ok")
    for i, t in enumerate(tasks):
        D = t["period_ms"] * 1000.0
        ok = R[i] <= D
        print(f"{t['task']:8s}{B[i]:6.0f} {R[i]:12.1f} {t['r_max_us']:14.1f} {D:9.0f}  "
              f"{'yes' if ok else 'NO'}")
        rows.append((t["task"], t["prio"], t["period_ms"], t["work_us"], f"{C[i]:.1f}",
                     f"{B[i]:.0f}", f"{R[i]:.1f}", f"{t['r_max_us']:.1f}", int(D), ok))
    with open(RES / "rta.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["task", "prio", "period_ms", "budget_us", "c_max_us", "blocking_us",
                    "r_rta_us", "r_measured_us", "deadline_us", "meets"])
        w.writerows(rows)

    print("\nWhat if ...")
    for hz in (2000, 4000, 8000):                       # faster rate loop
        T2 = [dict(t) for t in tasks]
        T2[0]["period_ms"] = 1000.0 / hz
        U2 = U - C[0] / 1000.0 + C[0] / (1e6 / hz)
        R2 = rta(T2, C, B)
        worst = max(R2[i] / (T2[i]["period_ms"] * 1000.0) for i in range(n))
        print(f"  rate loop at {hz} Hz: U = {U2:.3f}, "
              f"{'all deadlines met' if worst <= 1 else 'deadlines MISSED'}"
              f" (rate R = {R2[0]:.0f} us, nav R = {R2[names.index('nav')]:.0f} us)")
    T3 = [dict(t) for t in tasks]                       # telemetry made most urgent
    T3[names.index("telem")]["prio"] = 9
    R3 = rta(T3, C, B)
    print(f"  telemetry at top priority: rate loop R = {R3[0]:.0f} us "
          f"(deadline 1,000 us: {'met' if R3[0] <= 1000 else 'MISSED'})")


if __name__ == "__main__":
    main()
