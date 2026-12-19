"""Checks for Chapter 44's labs: each result against a hand calculation, the design
log, an earlier chapter, or the other lab. Run the two labs first, then:

    tools/venv/bin/python labs/ch44/check_tools.py
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
FACTS = (HERE / "sources" / "web-facts.md").read_text()
LOG = (ROOT / "design" / "reference-drones.md").read_text()
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE))
N = [0, 0]


def check(name, ok):
    N[0] += 1
    N[1] += bool(ok)
    print(("PASS " if ok else "FAIL ") + name)


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def row(rid):
    m = re.search(rf"^\| {rid} \|.*$", LOG, re.M)
    return m.group(0) if m else ""


def group1_projects():
    import projects as P
    check("1 nine projects, P1 to P9", [p["code"] for p in P.PROJECTS] == P.ORDER
          == [f"P{k}" for k in range(1, 10)])
    for p in P.PROJECTS:
        ids = {m[0] for m in p["milestones"]}
        ok = all(q in ids for m in p["milestones"] for q in m[3])
        ok &= all(p[k] for k in ("goal", "specs", "bom", "milestones", "tests"))
        check(f"1 {p['code']} sheet complete, predecessors exist", ok)
    seen, stack = set(), []

    def acyclic(c):
        if c in stack:
            return False
        stack.append(c)
        ok = all(acyclic(n) for n in P.NEEDS.get(c, []))
        stack.pop()
        return ok
    check("1 project order has no loop", all(acyclic(c) for c in P.ORDER))
    d = j("projects.json")
    check("1 hours add up to 656", d["hours"] == sum(r["hours"] for r in d["projects"])
          == 656)
    check("1 weeks = hours / 12", all(near(r["weeks"], r["hours"] / 12, 0.051)
                                      for r in d["projects"]))
    check("1 critical path <= hours of each project",
          all(r["critical_hours"] <= r["hours"] for r in d["projects"]))


def group2_costs():
    d = j("projects.json")
    r = {x["code"]: x for x in d["projects"]}
    for c, bom in d["boms"].items():
        check(f"2 {c} parts = sum of its BOM", r[c]["parts"] ==
              sum(q * rs for _, q, rs, _, _ in bom))
    check("2 shared items 28,300 in all, P1 buys 20,800",
          d["shared"] == 28300 and r["P1"]["shared"] == 20800)
    check("2 all nine Rs 3,47,000", d["total"] == 347000 ==
          d["parts"] + d["shared"])
    check("2 P2 aircraft = RD-2S 41,700 + radio 3,500 <= R10's 50,000",
          r["P2"]["aircraft"] == 41700 + 3500 == 45200 <= 50000 and
          d["p2_vs_r10"]["rd2s"] == 41700)
    check("2 P1 under 250 g (nano)", r["P1"]["mass_g"] <= 250)
    check("2 P2 + P6 under R1's 2,000 g", d["p6_mass"] == round(
        r["P2"]["mass_g"] + r["P6"]["mass_g"], 1) <= 2000)
    check("2 P7 = R227's 3.188 kg", near(r["P7"]["mass_g"], 3188, 0.5))
    check("2 P7 + P8 = R242's 4.146 kg", near(r["P7"]["mass_g"] + r["P8"]["mass_g"],
                                             4146, 0.5))
    fq = sum(q * g for _, q, _, g, _ in d["boms"]["P9"][:11])
    check("2 fleet quad 501 g, two of them in P9", near(fq, 501, 0.5) and
          near(r["P9"]["mass_g"], 2 * fq, 0.5))
    cam = next(b for b in d["boms"]["P7"] if "camera" in b[0])
    check("2 camera is 43 % of RD-3's aircraft cost",
          round(100 * cam[2] / r["P7"]["aircraft"]) == 43)
    check("2 one handset per safety pilot in P9 (P1's + 2)",
          sum(b[1] for b in d["boms"]["P9"] if "andset" in b[0]) == 2)


def group3_schedule():
    d = j("projects.json")
    pl, pn = d["plan"], d["plain"]
    work_days = 656 / 2
    check("3 overlap plan no shorter than the work itself",
          pl["days"] >= math.ceil(work_days * 7 / 6) - 1)
    check("3 overlap 56.6 weeks, plain 70.1, saved 13.5",
          pl["weeks"] == 56.6 and pn["weeks"] == 70.1 and d["saved_weeks"] == 13.5)
    check("3 overlap wastes fewer days (11 against 91)",
          pl["idle_days"] == 11 and pn["idle_days"] == 91)
    import projects as P
    for c, needs in P.NEEDS.items():
        check(f"3 {c} starts after {', '.join(needs)} end",
              all(pl["span"][c][0] >= pl["span"][n][1] - 0.15 for n in needs))
    check("3 cash ends at the total", d["cash"][-1][1] == d["total"])
    check("3 cash never falls", all(b[1] >= a[1] for a, b in zip(d["cash"],
                                                                  d["cash"][1:])))
    ps = d["paths"]
    check("3 every path shorter and cheaper than all nine",
          all(v["weeks"] < pl["weeks"] and v["total"] < d["total"]
              for v in ps.values()))
    check("3 firmware path most hours per rupee, aircraft fewest",
          max(ps, key=lambda k: ps[k]["hours"] / ps[k]["total"]) == "firmware" and
          min(ps, key=lambda k: ps[k]["hours"] / ps[k]["total"]) == "aircraft")


def group4_trace():
    d = j("projects.json")
    check("4 chapters 1 to 43 all used", len(d["coverage"]) == 43 and
          not d["missing_chapters"])
    check("4 60 tests, methods add up", len(d["tests"]) == 60 ==
          sum(d["methods"].values()))
    check("4 no test cites a missing requirement", not d["bad_refs"])
    check("4 four new tests, named", d["new_tests"] ==
          ["P1 1.4", "P1 1.6", "P3 3.6", "P5 5.1"])
    for t in d["tests"]:
        for rid in t["refs"]:
            if not row(rid):
                check(f"4 {rid} in the log", False)


def group5_hover():
    h = j("projects.json")["hover_p1"]
    T = h["mass_kg"] * 9.81 / 4
    A = math.pi * (0.0762 / 2) ** 2
    p = T ** 1.5 / math.sqrt(2 * 1.225 * A)
    check("5 thrust per rotor 0.352 N", near(T, h["thrust_n"], 5e-4))
    check("5 ideal power 1.97 W", near(p, h["p_ideal_w"], 0.01))
    elec = 4 * p / 0.5 / 0.75
    check("5 electric power 21.0 W", near(elec, h["p_elec_w"], 0.1))
    wh = 11.1 * 0.45 * 0.8
    check("5 hover 11.4 min", near(wh / elec * 60, h["minutes"], 0.1))


def group6_audit():
    a = j("acceptance.json")
    au = a["audit"]
    check("6 13 values audited, every phrase found in its row",
          len(au) == 13 and all(x["in_row"] for x in au))
    bad = sorted(x["param"] for x in au if not x["ok"])
    check("6 two differ: FS_OPTIONS, BATT_FS_LOW_ACT", bad ==
          ["BATT_FS_LOW_ACT", "FS_OPTIONS"])
    check("6 R278 says 26, R211 says SmartRTL", "`FS_OPTIONS` 26" in row("R278") and
          "SmartRTL" in row("R211"))
    check("6 ECO-44 sets the log's values", a["eco"] == {"FS_OPTIONS": 26,
                                                        "BATT_FS_LOW_ACT": 3})
    check("6 survey plan passes, fence plan fails",
          a["plan"]["verdict"] == "PASS" and a["plan_fence"]["verdict"] == "FAIL")


def group7_flights():
    a = j("acceptance.json")
    f, dv = a["flights"], a["derived"]
    check("7 six flights, all finished", len(f) == 6 and
          all(x["finished"] for x in f.values()))
    check("7 every flight lands within 3 m of home except GNSS loss",
          all(x["land_from_home"] < 3 for k, x in f.items() if k != "gnss"))
    check("7 nominal: waypoints within 2 m", max(f["nominal"]["wp_miss"]) < 2)
    check("7 nominal mAh within 2 % of the plan's 544",
          abs(f["nominal"]["mah"] - 544) / 544 < 0.02)
    check("7 GCS silent: mission continues (R144, R278)", dv["gcs_mode_kept"] and
          4 <= dv["gcs_fs_after_s"] <= 6)
    check("7 radio lost: RTL within 1 s (R145)", f["rc"]["mode_after"] == "RTL" and
          f["rc"]["mode_change_s"] < 1)
    check("7 battery: SmartRTL and RTL as set", f["batt_srtl"]["mode_after"] ==
          "SMART_RTL" and f["batt_rtl"]["mode_after"] == "RTL")
    b = dv["batt"]
    check(f"7 SmartRTL path about 12x, about 1.8x the charge ({b['path_ratio']}x, "
          f"{b['mah_ratio']}x)",                              # SITL: varies a little
          near(b["path_ratio"], 12.0, 0.5) and near(b["mah_ratio"], 1.81, 0.08))
    check("7 fence overshoot <= 25 m (Worked example 25.11)",
          0 < dv["fence_overshoot_m"] <= 25)
    g = dv["gnss"]
    check("7 GNSS loss: Land, within R194's 360 m, no climb",
          f["gnss"]["mode_after"] == "LAND" and g["from_loss_m"] < 360 and
          g["max_true_alt_after"] < 31)
    check("7 GNSS drift = dead reckoning + coasting (roughly)",
          g["from_loss_m"] <= g["dead_reckoned_m"] + g["land_drift_m"] + 1)
    check("7 no fault made RD-2 climb", all(x.get("max_alt_after", 30) < 31
                                            for x in f.values()))


def group8_sources_and_chapter():
    for q in ["in 2008", "master's degree at ETH Zurich", "team of 14 fellow students",
              "indoor autonomy category in 2009", "The fourth rewrite",
              "July 2012 - PX4", "Nov 2013 - Pixhawk",
              "created MAVLink, Pixhawk, PX4, and QGroundcontrol"]:
        check(f"8 source holds: {q}", q in FACTS)
    ch = ROOT / "book" / "chapters" / "ch44.typ"
    if ch.exists():
        text = ch.read_text()
        for n in ["56.6", "70.1", "3,47,000", "45,200", "11.4", "312.5", "20.5",
                  "79.4", "7.2", "1,759.3", "4.146"]:
            check(f"8 chapter quotes {n}", n in text)
    else:                                   # the companion has no book source
        print("SKIP  8 the chapter quotes these numbers: book/chapters/ is not in the "
              "companion (11 checks)")


if __name__ == "__main__":
    for g in (group1_projects, group2_costs, group3_schedule, group4_trace,
              group5_hover, group6_audit, group7_flights, group8_sources_and_chapter):
        g()
    print(f"{N[1]} of {N[0]} checks pass")
