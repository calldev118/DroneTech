"""Checks for Chapter 45's labs: each result against a hand calculation, the design
log, an earlier chapter, or another lab. Run the three labs first, then:

    tools/venv/bin/python labs/ch45/check_tools.py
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


def group1_learned():
    d = j("learned.json")
    c = d["cases"]
    check("1 weights: 4-32-32-1 has (4+1)32 + (32+1)32 + (32+1) = 1,249",
          d["weights"] == 5 * 32 + 33 * 32 + 33 == 1249)
    check("1 400 flights x 2 s x 400 Hz = 320,000 samples", d["samples"] == 400 * 2 * 400)
    check("1 training span reaches the 20 deg steps", near(d["span"]["angle_err_deg"], 20, 0.5))
    check("1 trained: rms error below 1 % of the torque span",
          d["rms_train"] < 0.01 * d["span"]["u_nm"] * 2)
    n, t = c["nominal 20"], c["truth 20"]
    check("1 in distribution: overshoot within 0.5 % of the PID",
          near(n["net"]["overshoot_pct"], n["pid"]["overshoot_pct"], 0.5))
    check("1 in distribution: settling within 0.02 s of the PID",
          near(n["net"]["settle_s"], n["pid"]["settle_s"], 0.02))
    check("1 in distribution: torque within 0.01 N m of the expert",
          n["net"]["rms_vs_expert"] < 0.01)
    check("1 rig truth: both overshoot more than on the model (Ch 21)",
          t["pid"]["overshoot_pct"] > n["pid"]["overshoot_pct"] + 2 and
          t["net"]["overshoot_pct"] > n["net"]["overshoot_pct"] + 2)
    s = c["step 60"]
    check("1 60 deg step: the clone overshoots over 5 %, the PID under 1 %",
          s["net"]["overshoot_pct"] > 5 and s["pid"]["overshoot_pct"] < 1)
    check("1 60 deg step: the clone's torque stays inside its training span",
          s["net"]["u_peak"] < d["span"]["u_nm"] < s["pid"]["u_peak"])
    g = c["gust"]
    check("1 gust: the clone tips over 1.5 times as far as the PID",
          g["net"]["peak_deg"] > 1.5 * g["pid"]["peak_deg"])
    macs = 4 * 32 + 32 * 32 + 32
    check("1 worked example: 1,184 multiply-adds, 473,600 a second at 400 Hz",
          macs == 1184 and macs * 400 == 473600)
    us = (2 * macs + 64 * 50) / 480e6 * 1e6
    check("1 worked example: about 12 us a step, 0.5 % of 2.5 ms",
          near(us, 11.7, 0.1) and near(us / 2500 * 100, 0.47, 0.05))


def group2_energy():
    import frontiers as F
    e = j("frontiers.json")["energy"]
    a = 4 * math.pi * 0.127 ** 2
    p2 = (2.0 * 9.807) ** 1.5 / math.sqrt(2 * 1.225 * a) / 0.65 / 0.80
    check("2 hover power at 2 kg by hand: 237.1 W", near(e["p_2kg_w"], p2, 0.1) and
          near(p2, 237.1, 0.1))
    check("2 study build 219.8 W within 3 % of Lab 31's frame file (R193)",
          abs(e["p_study_w"] / e["p_r193_w"] - 1) < 0.03 and "14.99 A" in row("R193"))
    check("2 pack: 8 x 3.6 V x 4.5 Ah / 0.641 kg = 202 Wh/kg",
          near(e["pack_wh_kg"], 129.6 / 0.641, 0.1))
    li = e["stores"]["Li-ion 21700 (RD-2 today)"]
    t = 0.7394 * 129.6 / 0.641 * 0.8 / p2 * 60
    check("2 Li-ion at 2 kg by hand: 30.3 min", near(li["minutes"], t, 0.15) and
          near(t, 30.3, 0.1))
    check("2 R1: 2,000 g minus the 1,260.6 g without packs leaves 739 g",
          li["store_g"] == 739 and "2.0 kg" in row("R1"))
    check("2 order: LiPo < Li-ion < hydrogen < silicon at 2 kg",
          e["stores"]["LiPo 4S"]["minutes"] < li["minutes"] <
          e["stores"]["Hydrogen fuel cell"]["minutes"] <
          e["stores"]["Silicon-anode Li-ion"]["minutes"])
    fixed = 0.10 + 1.3 * p2 / 800
    check("2 hydrogen fixed mass 485 g", e["h2_fixed_g"] == round(fixed * 1000) == 485)
    eh = 33330 * 0.05 * 0.5
    tc = fixed * 0.8 * 202.18 * eh / (p2 * (eh - 202.18)) * 60
    check("2 crossover with Li-ion by the formula: 26 min",
          near(e["crossover_min"]["Li-ion 21700 (RD-2 today)"], tc, 0.3) and near(tc, 26.2, 0.3))
    check("2 crossover with silicon: about 70 min",
          near(e["crossover_min"]["Silicon-anode Li-ion"], 69.5, 0.5))
    check("2 tank parity 3.5 % (hydrogen = Li-ion at 2 kg)",
          near(e["h2_tank_parity_pct"], 5 * li["minutes"] /
               e["stores"]["Hydrogen fuel cell"]["minutes"], 0.05))
    m60 = e["mass_g_for_minutes"]["60"]
    check("2 an hour: hydrogen 841 g, Li-ion 1,466 g (check yourself 45.1)",
          near(m60["Hydrogen fuel cell"], 841, 2) and
          near(m60["Li-ion 21700 (RD-2 today)"], 1466, 2))
    check("2 same model in the lab and here", near(F.hover_power(2.0), p2, 0.01))


def group3_disc():
    d = j("frontiers.json")["disc"]
    for name, v in d["classes"].items():
        pw = math.sqrt(v["dl_n_m2"] / 2.45) / {"RD-2": 0.65, "Multirotor air taxi": 0.65,
                                                "Helicopter (R44 class)": 0.70,
                                                "Tilt-rotor air taxi": 0.70,
                                                "Ducted-fan jet": 0.75}[name]
        check(f"3 {name}: W/N from the disc loading", near(v["w_per_n"], pw, 0.03))
    t = d["classes"]["Multirotor air taxi"]
    w = 600 * 9.807
    p = w ** 1.5 / math.sqrt(2 * 1.225 * w / 400) / 0.65
    check("3 600 kg air taxi: 115.7 kW by hand", near(t["hover_kw"], p / 1000, 0.05) and
          near(p, 115700, 100))
    check("3 four minutes of taxi hover: 9.07 kWh", near(d["taxi_hover_kwh_4min"],
                                                         p / 0.85 * 4 / 60 / 1000, 0.01))
    r = d["classes"]["RD-2"]
    check("3 RD-2: 92 N/m2 and 9.4 W/N", near(r["dl_n_m2"], 92.0, 0.1) and
          near(r["w_per_n"], 9.43, 0.01))
    check("3 ratio: taxi/RD-2 W/N = sqrt(400/92) = 2.1",
          near(t["w_per_n"] / r["w_per_n"], math.sqrt(400 / 92.0), 0.02))
    tr = 1200 * 9.807 * math.sqrt(1000 / 2.45) / 0.70
    check("3 check yourself: 1,200 kg tilt-rotor 340 kW", near(tr / 1000, 339.6, 0.3))


def group4_utm():
    import frontiers as F
    u = j("frontiers.json")["utm"]
    check("4 closest: head-on flights meet",
          F.closest((0, 0, 1000, 0, 0, 100), (1000, 0, 0, 0, 0, 100), 50))
    check("4 closest: parallel flights 100 m apart do not",
          not F.closest((0, 0, 1000, 0, 0, 100), (0, 100, 1000, 100, 0, 100), 50))
    check("4 closest: same path, 10 min apart, do not",
          not F.closest((0, 0, 1000, 0, 0, 100), (0, 0, 1000, 0, 600, 700), 50))
    for mode in ("hub", "p2p"):
        ns = sorted(int(k) for k in u[mode])
        cs = [u[mode][str(k)]["conflicts"] for k in ns]
        check(f"4 {mode}: conflicts grow with traffic", cs[-1] > cs[-2] > cs[-3])
    h = u["hub"]
    check("4 hub: doubling traffic multiplies conflicts by 3 to 5 (about N^2)",
          all(3 <= h[b]["conflicts"] / h[a]["conflicts"] <= 5
              for a, b in (("100", "200"), ("200", "400"))))
    check("4 hub: every conflict between departures less than 30 s apart",
          all(h[k]["departing_30s_pct"] == 100 for k in h if h[k]["conflicts"] > 0))
    check("4 hub delays more than random points at 400 an hour",
          h["400"]["delayed_pct"] > 2 * u["p2p"]["400"]["delayed_pct"])
    check("4 worked example: per pair about 0.002 at the hub",
          all(0.0018 <= h[k]["per_pair"] <= 0.0032 for k in ("50", "100", "200", "400")))
    check("4 worked example: 800 x 799 / 2 x 0.002 = 639",
          round(800 * 799 / 2 * 0.002) == 639)


def group5_radar():
    r = j("frontiers.json")["radar"]
    check("5 R ~ sigma^(1/4): 0.01 m2 at 3.16 km", near(r["RD-2 class drone"], 3.16, 0.005))
    check("5 bird and drone alike", r["large bird"] == r["RD-2 class drone"])
    check("5 check yourself: 0.001 m2 at 12 km reference = 2.13 km",
          near(12 * 0.001 ** 0.25, 2.13, 0.01))


def group6_career():
    import career as C
    c = j("career.json")
    check("6 37 skills, numbered 1 to 37", [s[0] for s in C.SKILLS] == list(range(1, 38)))
    check("6 every chapter 1 to 44 is taught by a skill", c["missing"] == [] and
          c["chapters"] == list(range(1, 45)))
    check("6 every skill is used by some role", c["skills_unused"] == [])
    check("6 eleven roles", len(C.ROLES) == 11)
    ok = all(1 <= k <= 37 for core, sup, _ in C.ROLES.values() for k in core + sup)
    check("6 roles name only real skills", ok)
    check("6 no skill both core and supporting in a role",
          all(not set(core) & set(sup) for core, sup, _ in C.ROLES.values()))
    caps = {p for s in C.SKILLS for p in s[3]}
    check("6 capstones are P1 to P9, all used", caps == {f"P{k}" for k in range(1, 10)})
    sys.path.insert(0, str(ROOT / "labs" / "ch44"))
    import projects as P44
    check("6 paths agree with Lab 44.1", all(C.PATHS[k] == P44.PATHS[k] for k in P44.PATHS))
    check("6 P2 proves the most skills (13)", c["lifts"]["P2"] == 13 ==
          max(c["lifts"].values()))
    check("6 P4 proves 9 skills", c["lifts"]["P4"] == 9)
    check("6 after the book: mean level 1.86", near(c["mean_level"]["book"], 1.86, 0.005))
    t = c["table"]
    check("6 after the book: avionics 0.60, autonomy best at 0.81",
          near(t["book"]["Avionics and electronics engineer"], 0.595, 0.001) and
          c["best"]["book"] == "Autonomy and robotics software engineer")
    check("6 all capstones: every role at 1.0", all(v == 1.0 for v in t["book + all"].values()))
    check("6 electronics path: avionics 1.0",
          t["book + electronics"]["Avionics and electronics engineer"] == 1.0)
    check("6 every role's own path lifts it above the book",
          all(c["own_path"][r] > t["book"][r] for r in C.ROLES))
    cost = P44.path_cost(["P1", "P2", "P3"])
    check("6 worked example: P1, P2, P3 = 267 h, Rs 1,07,150, 22.3 weeks",
          cost["hours"] == 267 and cost["total"] == 107150 and cost["weeks"] == 22.3)
    md = (RES / "checklist.md").read_text()
    check("6 checklist.md has 37 rows", len(re.findall(r"^\| \d+ \|", md, re.M)) == 37)
    lv = C.profile_book()
    ex = C.fit(lv, "Avionics and electronics engineer")
    check("6 fit by hand: avionics after the book",
          near(ex[0], (2 * (2 / 3) * 3 + 2 * (1 / 3) * 2 + 2 * 1 + 2 * 0.5) / 14, 0.001))


def group7_sources():
    for q in ["Swift wins 5 out of 9 races against A. Vanover", "half-second lead",
              "beating three former DCL world champions", "10 small autonomous flying drones",
              "About 1,000 drones", "33,615", "22,580", "12 high-lift motors",
              "will not incorporate first flight", "filed for insolvency on 28 October",
              "for the second time", "Karlsruhe Local Court on 26 December 2024",
              "€10 million", "has obtained the type certificate",
              "first batch of air operator certificates", "first half of 2027",
              "6 electric tilt-propeller units", "12 small propellers", "up to 200",
              "450 Wh/kg", "two hours of flight time", "missed its December 7 deadline",
              "September 16, 2023", "March 16, 2024", "January 26, 2023",
              "Soft Kill", "Red Fort", "14 beneficiaries", "23 PLI beneficiaries",
              "banning import of foreign drones", "Drone Shakti", "Rs. 1261 Crore",
              "15,000 selected Women SHGs", "global drone hub by 2030",
              "over five lakh jobs", "close to a lakh drone pilots",
              "94 per cent premium", "Rs 137 crore", "first Type Certificate (TC)",
              "51.78 per cent", "60% stake", "industry-led body"]:
        check(f"7 source holds: {q}", q in FACTS)


def group8_chapter_and_log():
    ch = ROOT / "book" / "chapters" / "ch45.typ"
    if ch.exists():
        text = ch.read_text()
        for n in ["320,000", "1,249", "7.2 %", "73°", "30.3", "42.9", "57.3", "485 g",
                  "3.53", "115,700", "9.07", "36.6", "51.5 %", "3.16", "1,07,150", "1.86",
                  "0.60", "13 of the 37"]:
            check(f"8 chapter quotes {n}", n in text)
        check("8 the chapter's checklist has 37 rows",
              len(re.findall(r"^    \[\d+\], \[", text, re.M)) >= 37)
    else:                                   # the companion has no book source
        print("SKIP  8 the chapter quotes these numbers: book/chapters/ is not in the "
              "companion (19 checks)")
    for rid in ("R314", "R315", "R316", "R317", "R318", "R319", "R320"):
        check(f"8 design log has {rid}", row(rid) != "")


if __name__ == "__main__":
    for g in (group1_learned, group2_energy, group3_disc, group4_utm, group5_radar,
              group6_career, group7_sources, group8_chapter_and_log):
        g()
    print(f"{N[1]} of {N[0]} checks pass")
