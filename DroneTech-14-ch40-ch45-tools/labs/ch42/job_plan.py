"""Lab 42.4 (the chapter's exercise): plan a fully legal paid drone job in India.

The job: a thermal inspection of a solar plant for a paying client, flown at 25 m (R204),
on site A of Lab 42.2 (8.08 km from an airport's perimeter: green up to 60 m). Every
step is a task with a duration and the tasks it must wait for; the critical-path method
(CPM) finds the earliest flight day and the chain of tasks that sets it.

Three plans are compared:
  1. RD-2 itself: a paid job is not a model-RPAS flight, so RD-2 needs a type
     certificate (rule 6): QCI or a testing entity reports within 60 days (rule 9(2)),
     DGCA issues within 15 days of the report (rule 9(3)).
  2. A drone that already has a type certificate (bought, with a thermal camera).
  3. Plan 2 on site B (6.27 km: yellow from the ground), which adds an ATC permission.
Durations from the rules are marked (rule); the others are ASSUMED and should be
replaced by quotes from the RPTO, the dealer, the insurer and the ATC unit.

    tools/venv/bin/python labs/ch42/job_plan.py

Writes results/job_plan.json.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# (id, label, days, after, source)
COMMON = [
    ("brief", "Client brief, scope, contract, privacy notice", 3, [], "ASSUMED"),
    ("rpto", "RPTO course and test (pilot)", 5, ["brief"], "ASSUMED"),
    ("rpc", "RPTO applies on eGCA; RPC issued", 7, ["rpto"], "rule 34(2): within 7 days"),
    ("uin", "Register the drone: UIN on eGCA", 2, ["tc"], "ASSUMED (rule 15 needs the TC number)"),
    ("ins", "Third-party insurance policy", 3, ["uin"], "ASSUMED (rule 44)"),
    ("sora", "Site visit, risk assessment, mission sheet (R251)", 2, ["brief"], "ASSUMED"),
    ("fly", "Flight day: map checked again, then fly", 1,
     ["rpc", "ins", "sora", "perm"], "rule 21 (and rule 24's temporary red zones)"),
    ("data", "Process, report, deliver; delete per contract", 5, ["fly"], "ASSUMED"),
]
PLANS = {
    "1 RD-2 (needs its own TC)": dict(tasks=[
        ("docs", "Type-certificate file for RD-2 (Ch 43)", 30, ["brief"], "ASSUMED"),
        ("qci", "QCI / testing entity examines and tests", 60, ["docs"], "rule 9(2): within 60 days"),
        ("tc", "DGCA issues the type certificate", 15, ["qci"], "rule 9(3): within 15 days"),
        ("perm", "No permission (green to 60 m, flying at 25 m)", 0, ["sora"], "rule 22(2)"),
    ]),
    "2 Type-certified drone": dict(tasks=[
        ("tc", "Buy a type-certified drone with a thermal camera", 14, ["brief"], "ASSUMED delivery"),
        ("perm", "No permission (green to 60 m, flying at 25 m)", 0, ["sora"], "rule 22(2)"),
    ]),
    "3 Certified drone, site B (yellow)": dict(tasks=[
        ("tc", "Buy a type-certified drone with a thermal camera", 14, ["brief"], "ASSUMED delivery"),
        ("perm", "Permission from the ATC authority (yellow zone)", 21, ["sora"], "ASSUMED lead time (rule 22(1))"),
    ]),
}


def cpm(tasks):
    """Forward and backward pass. Returns per-task ES, EF, LS, LF, slack and the
    project length; durations in days, a task starts the day after the latest of the
    tasks it waits for ends (ES = max EF of predecessors)."""
    t = {i: dict(label=l, d=d, after=a, src=s) for i, l, d, a, s in tasks}
    order, seen = [], set()

    def visit(i):
        if i in seen:
            return
        for p in t[i]["after"]:
            visit(p)
        seen.add(i)
        order.append(i)
    for i in t:
        visit(i)
    for i in order:
        t[i]["ES"] = max((t[p]["EF"] for p in t[i]["after"]), default=0)
        t[i]["EF"] = t[i]["ES"] + t[i]["d"]
    end = max(v["EF"] for v in t.values())
    for i in reversed(order):
        succ = [j for j in t if i in t[j]["after"]]
        t[i]["LF"] = min((t[j]["LS"] for j in succ), default=end)
        t[i]["LS"] = t[i]["LF"] - t[i]["d"]
        t[i]["slack"] = t[i]["LS"] - t[i]["ES"]
    crit = [i for i in order if t[i]["slack"] == 0 and t[i]["d"] > 0]
    return t, end, crit


def main():
    RES.mkdir(exist_ok=True)
    out = {}
    for name, p in PLANS.items():
        tasks = COMMON + p["tasks"]
        t, end, crit = cpm(tasks)
        fly = t["fly"]["ES"]
        # rule 23: a zone change needs 7 days, so read the map on day fly - 7 (after
        # the site visit) and again on the flight day (rule 21; rule 24's 96 h zones)
        map7 = fly - 7
        assert map7 >= t["sora"]["EF"], "the T-7 check falls before the site visit"
        out[name] = dict(tasks=t, length_days=end, first_flight_day=fly, critical=crit,
                         map_check_day=map7)
        print(f"{name}: first flight on day {fly}, job done on day {end}; map read on "
              f"day {map7} and {fly}; critical: " + " -> ".join(crit))
        for i, v in sorted(t.items(), key=lambda kv: kv[1]["ES"]):
            print(f"    {v['ES']:>4}-{v['EF']:<4} slack {v['slack']:>3}  {v['label']}"
                  f"  [{v['src']}]")
    # the map check: rule 23 means no zone change made after day fly-7 can be in force
    out["checks"] = dict(rule_23_notice_days=7, rule_24_temp_red_max_h=96,
                         rule_30_report_h=48)
    json.dump(out, open(RES / "job_plan.json", "w"), indent=1)
    print("wrote results/job_plan.json")


if __name__ == "__main__":
    main()
