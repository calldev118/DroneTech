"""Checks for Chapter 43's labs: each result against a hand calculation, a source, an
earlier chapter, or another lab. Run the seven labs first, then:

    tools/venv/bin/python labs/ch43/check_tools.py
"""
import csv
import json
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
FACTS = (HERE / "sources" / "web-facts.md").read_text()
N = [0, 0]


def check(name, ok):
    N[0] += 1
    N[1] += bool(ok)
    print(("PASS " if ok else "FAIL ") + name)


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def group1_trace():
    t = j("trace.json")
    rows = list(csv.DictReader((RES / "rtm.csv").open()))
    check("1 the log holds R1..R295, each once", [r["id"] for r in rows] ==
          [f"R{k}" for k in range(1, 296)] and t["n"] == 295)
    check("1 drones add up", sum(t["by_drone"].values()) == 295)
    check("1 levels add up", sum(t["by_level"].values()) == 295)
    check("1 status adds up", sum(t["by_status"].values()) == 295)
    check("1 rows with 1, 2, 3 methods add up", sum(t["n_methods"].values()) == 295)
    check("1 every row has a method", all(r["methods"] for r in rows))
    log = (ROOT / "design" / "reference-drones.md").read_text()
    check("1 R51 says it replaces R21 (a superseded row)",
          "replaces R21" in log and 21 in t["superseded"])
    check("1 R1 is cited by R71 and R181", {71, 181} <= set(t["impact_R1"]))
    check("1 impact of R35 includes R72's (it cites R72's chain)",
          set(t["impact_R72"]) <= set(t["impact_R35"]))
    check("1 R10 'verified' by Ch 14 but never costed: Lab 43.3 finds 1.82x",
          t["examples"]["R10"]["status"] == "in book")
    check("1 most requirements still wait for hardware", t["by_status"]["hardware"]
          > t["by_status"]["in book"])


def group2_trade():
    t = j("trade.json")
    w = t["weights"]
    check("2 AHP weights sum to 1", near(sum(w.values()), 1, 1e-3))
    check("2 consistency ratio below 0.10", t["cr"] < 0.10)
    check("2 lambda_max >= n (6)", t["lambda_max"] >= 6 - 1e-9)
    tot = {o: sum(w[c] * s[c] for c in w) for o, s in t["options"].items()}
    check("2 totals recomputed by hand", all(near(tot[o], t["totals"][o], 2e-3)
                                            for o in tot))
    check("2 P(first) sums to 1", near(sum(t["p_first"].values()), 1, 1e-9))
    check("2 the race is close: top two within 0.01",
          sorted(t["totals"].values())[-1] - sorted(t["totals"].values())[-2] < 0.01)
    check("2 the winner changes as the supply weight passes the chosen 0.23",
          t["switch_supply"][0][0] == 0.23)
    check("2 FC has the most interfaces", max(t["degree"], key=t["degree"].get)
          == "FC")
    check("2 every interface names a requirement or 'new'",
          all(re.match(r"R\d+$", i[4]) for i in t["ifaces"]))
    check("2 55 possible pairs for 11 subsystems", t["possible_pairs"] == 55)


def group3_bom():
    b = j("bom.json")
    s = b["survey (as built)"]
    check("3 BOM mass = R224's 1,901.6 g", near(s["mass_g"], 1901.6, 0.05))
    check("3 groups as R72: battery 641 g, propulsion 372 g, avionics 150 g",
          near(s["by_asm"]["RD2-300 Battery"][0], 641, 0.01)
          and near(s["by_asm"]["RD2-200 Propulsion"][0], 372, 0.01)
          and near(s["by_asm"]["RD2-400 Avionics"][0], 150, 0.01))
    check("3 study build breaks R10 (Rs 50,000)", b["r10"]["study"] > 50000)
    check("3 ratio 1.82", near(b["r10"]["ratio"], 90860 / 50000, 0.005))
    check("3 RD-2S meets R10", b["rd2s"]["cost"] <= 50000)
    check("3 FC + PM02 = the listed bundle Rs 33,560",
          28000 + 5560 == 33560 and "33,560" in FACTS)
    check("3 ZT6 price as listed (Rs 2,14,999 + GST)", "2,14,999" in FACTS)
    check("3 motor price is the listed USD 46.90 + import", "46.90" in FACTS)
    check("3 ZT6 is about two thirds of the survey build",
          near(215000 / s["cost"], 0.68, 0.01))
    lc = b["learning"]
    check("3 Wright: unit 100 = 16 x 100^log2(0.85)",
          near(lc["100"][0], 16 * 100 ** math.log2(0.85), 0.01))
    check("3 Wright: doubling 1 -> 2 gives 85 %", near(lc["2"][0], 13.6, 1e-6))
    u = b["unit_cost"]
    check("3 unit cost falls with volume", u["1"]["unit"] > u["100"]["unit"]
          > u["1000"]["unit"])
    biz = b["business"]
    check("3 price gives a 35 % margin", near(1 - biz["var"] / biz["price"], 0.35,
                                              0.002))
    check("3 NRE recovered in 19 units", b["breakeven_units"] ==
          math.ceil(sum(b["nre"].values()) / (biz["price"] - biz["var"])))
    check("3 service revenue = crews x days x MW x rate",
          biz["rev"] == biz["crews"] * biz["days"] * biz["mw_day"] * biz["rate_mw"])
    check("3 a motor change touches many requirements (where-used > 30)",
          len(b["where_used"]["RD2-201"]) > 30)


def group4_env():
    e = j("envtest.json")
    check("4 GEVS overall within 1 % of the published 14.1 Grms",
          near(e["gevs"]["grms"], 14.1, 0.141) and "14.1 Grms" in FACTS)
    check("4 the slopes are 6 dB per octave", all(near(abs(x), 6, 0.05) for x in
                                                 e["gevs"]["slopes_db_oct"][::2]))
    check("4 acceptance at -3 dB is 1/sqrt(2) of qualification",
          near(e["gevs_accept_grms"], e["gevs"]["grms"] / math.sqrt(2), 0.02))
    m = e["miles"]["fc"]
    check("4 Miles by hand: sqrt(pi/2 x 30 x 5 x PSD)",
          near(m["grms"], math.sqrt(math.pi / 2 * 30 * 5 * m["psd"]), 1e-3))
    check("4 PSD at 30 Hz on the +6 dB/oct slope", near(m["psd"],
                                                        0.026 * (30 / 20) ** 2,
                                                        0.002))
    check("4 zero-failure test = MTBF x ln(10) at 90 %",
          near(e["demo"]["0"], 400 * math.log(10), 0.6))
    check("4 same as Chapter 41's 2,303 h for 1,000 h", near(1000 * math.log(10),
                                                            2303, 0.6))
    check("4 OC: true MTBF = demonstrated passes 10 % of the time",
          near(e["oc"]["1"], 0.10, 1e-3))
    check("4 90 % pass needs about 22x", near(e["true_mtbf_for_90pc_pass"] / 400,
                                             21.85, 0.05))
    check("4 success run: 230 flights for 0.99 at 90 %",
          e["success_run"]["0.99"] == 230)
    check("4 Weibayes eta at confidence = Chapter 41's eta 744 h",
          near(e["weibayes"]["eta_c"], 744, 0.5))
    check("4 Arrhenius 0.7 eV, 40 -> 85 C about 26", near(e["arrhenius_40_85"], 26.0,
                                                         0.1))
    check("4 Coffin-Manson (100/25)^2.5 = 32", e["coffin_manson"] == 32.0)
    check("4 FAA: 'no acceptable percentage of failures'",
          "no acceptable percentage of failures" in FACTS)


def group5_line():
    li = j("line.json")
    bal = li["balance"]
    tasks = {t[0]: t for t in li["tasks"]}
    check("5 work content 7,920 s", bal["work"] == sum(t[2] for t in li["tasks"])
          == 7920)
    check("5 no station over takt", max(bal["loads"]) <= bal["takt"])
    check("5 stations >= theoretical minimum", bal["n"] >= bal["nmin"] ==
          math.ceil(7920 / 1350))
    where = {t: i for i, st in enumerate(bal["stations"]) for t in st}
    check("5 order kept: no task before its predecessors' station",
          all(where[p] <= where[t] for t in tasks for p in tasks[t][3]))
    check("5 efficiency = work / (n x takt)", near(bal["eff"], 7920 / (bal["n"] *
                                                                     1350), 1e-3))
    check("5 RTY = product of FPYs", near(li["rty"], math.prod(li["fpy"].values()),
                                          1e-4))
    s = li["sim"]
    check("5 Little's law within 5 %", abs(s["wip"] - s["little"]) / s["wip"] < 0.05)
    check("5 more variability, longer flow", li["sim_cv30"]["flow_min"] >
          s["flow_min"])
    check("5 DFA v4 index about 3x v3", near(li["dfa_v4"]["index"] /
                                            li["dfa_v3"]["index"], 3.15, 0.1))


def group6_quality():
    q = j("quality.json")
    check("6 PM02 fails gauge R&R (> 30 %)", q["grr"]["PM02"]["grr_pct"] > 30)
    check("6 jig shunt passes (< 10 %)", q["grr"]["shunt"]["grr_pct"] < 10)
    check("6 rule 1 fires at the first subgroup after the shift",
          q["rules"]["1 beyond 3 sigma"] == q["shift_subgroup"])
    check("6 one false alarm before the shift (8 on one side)",
          q["rules"]["8 on one side"] < q["shift_subgroup"])
    lim = q["limits"]
    check("6 UCL - center = A2 x R-bar", near(lim["ucl"] - lim["center"],
                                             0.577 * lim["r_center"], 2e-3))
    check("6 model: Cpk falls 1.53 -> 0.92", q["model_before"]["cpk"] == 1.534 and
          q["model_after"]["cpk"] == 0.92)
    check("6 six sigma's 3.4 DPMO is z = 4.5 one-sided",
          near(0.5 * math.erfc(4.5 / math.sqrt(2)) * 1e6, 3.4, 0.05))
    check("6 recall: 100 ESCs in 25 drones", q["recall"]["escs"] == 100 and
          q["recall"]["drones"] == 25)
    check("6 warranty: motors fail more in year 2 (wear-out)",
          q["warranty"]["2"]["p_drone"] > 5 * q["warranty"]["1"]["p_drone"])
    check("6 old fleet needs far more spare motors", q["spares_old"]["motor"]
          ["stock"] > 10 * q["spares_young"]["motor"]["stock"])


def group7_docs_and_facts():
    d = j("docset.json")
    check("7 20 documents, none with a missing source", d["n"] == 20 and
          not d["missing"])
    for q in ["applied to the FAA on May 21, 2018", "29 pounds",
              "ratio of 20 UA to 1 pilot", "Was the end product realized right?",
              "230 crore", "IS 16046 (Part 2):2018", "24 August 2022",
              "16 September 2026", "F3478-20"]:
        check(f"7 source holds: {q}", q in FACTS)
    ch = ROOT / "book" / "chapters" / "ch43.typ"
    if ch.exists():
        text = ch.read_text()
        for n in ["90,860", "41,700", "3,15,910", "921", "8,742", "86.7", "1,350",
                  "31.3", "14.1"]:
            check(f"7 chapter quotes {n}", n in text)
    else:                                   # the companion has no book source
        print("SKIP  7 the chapter quotes these numbers: book/chapters/ is not in the "
              "companion (9 checks)")


if __name__ == "__main__":
    for g in (group1_trace, group2_trade, group3_bom, group4_env, group5_line,
              group6_quality, group7_docs_and_facts):
        g()
    print(f"{N[1]} of {N[0]} checks pass")
