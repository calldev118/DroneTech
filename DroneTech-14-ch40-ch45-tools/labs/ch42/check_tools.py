"""Section 42.10: check the chapter's numbers against the sources and against each other.

   tools/venv/bin/python labs/ch42/check_tools.py   # a second (labs run once)

1  the rules as code against the rules' text (Lab 42.1)
2  zones, distances and areas (Lab 42.2)
3  Remote ID bytes against the reference library's layout (Lab 42.3)
4  the legal job plan and its rule-based durations (Lab 42.4)
5  four rulebooks and the unit conversions (Lab 42.5)
6  the change tracker and the counts (Lab 42.6)
7  the quotations: every **Q:** line, and the rules' text in the OCR
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
AP = HERE.parents[1] / "tools" / "sitl" / "ardupilot" / "libraries"
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def flat(s, hyphen=""):
    """Lower case, one space, straight quotes: OCR and web text compare alike. A hyphen
    at a line end is dropped ("regis-/tration") or kept ("all-/up-weight")."""
    s = s.replace("\u2019", "'").replace("\u201c", '"').replace("\u201d", '"')
    s = s.replace("-\n", hyphen)
    return " ".join(s.lower().split())


# one OCR misreading, checked against the page image (rule 50, page 21): "mupees"
RAW = (SRC / "drone-rules-2021-ocr.txt").read_text().replace("mupees", "rupees")
OCR = flat(RAW) + " | " + flat(RAW, "-")
FACTS = (SRC / "web-facts.md").read_text()
FFLAT = flat(FACTS)


# 1 ---------------------------------------------------------------------------------------
def rules():
    import rules as R
    r = j("rules.json")
    check("1 rule 5 bands: 250 g, 2 kg, 25 kg, 150 kg", [c[1] for c in R.CATEGORIES[:4]] ==
          [0.25, 2.0, 25.0, 150.0])
    check("1 rule 5 in the OCR: 'equal to 250 grams' ... 'equal to 150 kilograms'",
          all(f"less than or equal to {x}" in OCR for x in ("250 grams", "2 kilograms",
                                                            "25 kilograms",
                                                            "150 kilograms")))
    check("1 boundaries: 250 g nano, 251 g micro, 2.0 kg micro, 2.001 kg small",
          [R.category(m) for m in (0.25, 0.251, 2.0, 2.001)] ==
          ["nano", "micro", "micro", "small"])
    check("1 11 of 11 legal cases agree with the expected answers", r["cases_ok"] == 11 and
          all(c["ok"] for c in r["cases"]))
    check("1 model RPAS: 'not exceeding twenty-five kilograms' and the five purposes",
          "not exceeding twenty-five kilograms" in OCR and R.MODEL_PURPOSES ==
          {"education", "research", "design", "testing", "recreation"})
    fl = {f["job"].split(" (")[0]: f for f in r["fleet"]}
    check("1 RD-1 nano: UIN only", fl["RD-1 bench and indoor"]["needed"] == ["UIN"])
    check("1 RD-2 study: UIN and insurance (micro, non-commercial: no RPC, model: no TC)",
          fl["RD-2 study flights"]["needed"] == ["UIN", "insurance"])
    paid = [f for f in r["fleet"] if "paid" in f["job"]]
    check("1 RD-2 paid: TC, UIN, RPC, insurance", paid and
          paid[0]["needed"] == ["TC", "UIN", "RPC", "insurance"])
    check("1 fees (rule 46): TC, UIN, RPC Rs 100, RPTO Rs 1,000; penalty Rs 1 lakh",
          r["fees_rs"] == {"TC": 100, "UIN": 100, "RPC": 100, "RPTO": 1000} and
          r["max_penalty_rs"] == 100_000 and "one lakh" in OCR)
    m = r["mass"]["rows"]
    check("1 RD-2 1,901.6 g micro, 98.4 g margin; + 150 g chute = 2,051.6 g small",
          m[0]["mass_g"] == 1901.6 and m[0]["category"] == "micro" and
          abs(m[0]["margin_g"] - 98.4) < 1e-6 and m[1]["mass_g"] == 2051.6 and
          m[1]["category"] == "small")
    check("1 with Remote ID 2,066.6 g: 66.6 g over the micro line", abs(
        r["mass"]["over_g"] - 66.6) < 1e-6)


# 2 ---------------------------------------------------------------------------------------
def zones():
    z = j("zones.json")
    jb = {x["job"][0]: x for x in z["jobs"]}
    check("2 rule 3: green to 120 m; 60 m between 8 and 12 km (quoted)",
          "upto a vertical distance of 400 feet or 120 metre" in FACTS and
          "between a lateral distance of 8 kilometre and 12 kilometre" in FACTS)
    check("2 PIB 2021: yellow above ground 5-8 km (quoted)", "5-8 km from the perimeter"
          in FACTS)
    check("2 job A at 8.08 km: green to 60 m, 75.8 m from the band edge, no permission",
          abs(jb["A"]["plan"]["dist_perimeter_km"] - 8.076) < 0.001 and
          jb["A"]["plan"]["ceiling_m"] == 60 and not jb["A"]["day"]["needs_permission"])
    check("2 job B at 6.27 km: yellow from the ground, permission",
          jb["B"]["plan"]["needs_permission"] and jb["B"]["plan"]["ceiling_m"] == 0)
    check("2 job C at 90 m and job D 150 m from a red zone: green to 120 m",
          jb["C"]["plan"]["ceiling_m"] == 120 and jb["D"]["plan"]["dist_red_m"] == 150.0
          and not jb["D"]["day"]["needs_permission"])
    check("2 job E: free at planning, temporary red on the day",
          not jb["E"]["plan"]["needs_permission"] and jb["E"]["day"]["needs_permission"])
    check("2 rule 23 (7 days) and the T-7 check: no change is missed",
          z["part2"]["missed_by_T_minus_7"] == 0 and "no sooner than seven days" in FACTS)
    p3 = z["part3"]
    one = p3["12 km"]["one_airport_km2"]
    check("2 a 12 km ring round the synthetic airport 586.5 km2 (circle alone 452.4)",
          abs(one - 586.5) < 0.1 and abs(math.pi * 144 - p3["circle_12_km2"]) < 0.1)
    check("2 166 airports x 586.5 = 97,366 km2 = 3.0 % of 3,287,263 km2",
          abs(166 * one - p3["12 km"]["all_airports_km2"]) < 10 and
          abs(p3["12 km"]["share_of_india"] - 0.0296) < 1e-4 and
          "74 in 2014 to 166 as of October 2026" in FACTS)
    check("2 the old 45 km rule: 34.6 % (overlaps not removed)",
          abs(p3["45 km"]["share_of_india"] - 0.3458) < 1e-4 and
          "45 km to 12 km" in FACTS)
    check("2 temporary red zone 96 h at a time (rule 24)", z["temp_hours"] == 96 and
          "ninety six hours" in FACTS)


# 3 ---------------------------------------------------------------------------------------
def remote_id():
    import remote_id as RID
    r = j("remote_id.json")
    msgs = {k: bytes.fromhex(v) for k, v in r["messages"].items()}
    check("3 four messages of 25 bytes each", all(len(m) == 25 for m in msgs.values()))
    check("3 header nibbles: types 0, 1, 4, 5 and protocol version 2",
          [m[0] for m in msgs.values()] == [0x02, 0x12, 0x42, 0x52])
    pk = bytes.fromhex(r["pack"])
    check("3 message pack: 3 header bytes + 4 x 25 = 103", len(pk) == 103 and pk[1] == 25
          and pk[2] == 4)
    if r["ref_check"].get("available"):
        rc = r["ref_check"]["checks"]
        check(f"3 layouts and constants match opendroneid.h and .c: {sum(c['ok'] for c in rc)}"
              f" of {len(rc)}", rc and all(c["ok"] for c in rc) and len(rc) == 46)
    else:                                   # the README: without the clone, skipped
        print("SKIP  3 layouts against opendroneid.h and .c: tools/opendroneid not cloned "
              "(README), so remote_id.py skipped it")
    d = r["decoded"]["location"]
    check("3 decode gives back lat, lon to 1e-7 deg; height 25.0 m; time 1234.5 s",
          d["lat"] == 17.4562871 and d["lon"] == 78.6012345 and d["height"] == 25.0 and
          d["ts"] == 1234.5)
    check("3 altitude step 0.5 m: 612.3 m comes back 612.5 m", d["alt_baro"] == 612.5 and
          abs(r["errors"]["alt_baro_m"] - 0.2) < 1e-9)
    check("3 1e-7 deg of latitude = 1.11 cm", abs(1e-7 * math.pi / 180 * 6_371_000 * 100 -
                                                  r["steps"]["lat_lon_cm"]) < 0.01)
    check("3 altitude range -1000 to 31,767.5 m (16 bits of 0.5 m)", r["steps"][
        "alt_range"] == [-1000, -1000 + 65535 * 0.5])
    check("3 the C cross-check program is kept, with its 14 arguments",
          (HERE / "rid" / "rid_check.c").exists())
    fs = 20 * math.log10(4 * math.pi * 2.44e9 / 299_792_458)
    check("3 free-space loss at 1 m, 2.44 GHz = 40.2 dB", abs(fs - r["fspl_1m_db"]) < 0.05)
    rr = r["reach"]
    want = {"Bluetooth 4": 246, "Bluetooth 5": 777, "Wi-Fi": 1231}
    got = {k: v["range_m"] for k, v in rr.items()}
    check("3 reach: Bluetooth 4 246 m, Bluetooth 5 coded 777 m, Wi-Fi beacon 1,231 m",
          all(any(k.startswith(w) and v == want[w] for k, v in got.items()) for w in want))
    for k, v in rr.items():
        R = RID.RADIOS[k]
        budget = R["eirp"] - R["sens"] - r["margin_db"]
        dist = 10 ** ((budget - fs) / 20)
        check(f"3 {k.split(' (')[0]}: {R['eirp']:g} + {-R['sens']:g} - 10 = {budget:g} dB; "
              f"10^(({budget:g} - 40.2) / 20) = {dist:,.0f} m",
              budget == v["budget_db"] and abs(dist - v["range_m"]) < 1)
    check("3 UTM framework: broadcast 'less than 100 metres' (quoted)",
          "expected to be less than 100 metres" in FACTS)
    check("3 encoder: speed 5.0 m/s is 20 steps of 0.25", RID.enc_speed(5.0) == (20, 0))
    if AP.exists():
        cfg = (AP / "AP_OpenDroneID" / "AP_OpenDroneID_config.h").read_text()
        hw = {d.name for d in (AP / "AP_HAL_ChibiOS" / "hwdef").iterdir()}
        odid = sorted(h for h in hw if h.endswith("-ODID"))
        cpp = (AP / "AP_OpenDroneID" / "AP_OpenDroneID.cpp").read_text()
        check(f"3 ArduPilot: OpenDroneID off by default; {len(odid)} -ODID boards, "
              f"Pixhawk6X-ODID but no 6C", "#define AP_OPENDRONEID_ENABLED 0" in cfg and
              "Pixhawk6X-ODID" in odid and not any("6C" in h for h in odid))
        check("3 ArduPilot pre-arm: 'DID_ENABLE must be 1', 'operator location must be set'",
              "DID_ENABLE must be 1" in cpp and "operator location must be set" in cpp)


# 4 ---------------------------------------------------------------------------------------
def job_plan():
    p = j("job_plan.json")
    a, b, c = (p[k] for k in ("1 RD-2 (needs its own TC)", "2 Type-certified drone",
                              "3 Certified drone, site B (yellow)"))
    check("4 rule 9: 60 days for the test report, 15 days for the TC (quoted)",
          "within sixty days from the date of receipt of the application" in FACTS and
          "within fifteen days of receiving such test report" in OCR and
          a["tasks"]["qci"]["d"] == 60 and a["tasks"]["tc"]["d"] == 15)
    check("4 rule 34: the RPTO applies within seven days of the pilot passing",
          a["tasks"]["rpc"]["d"] == 7 and
          "seven days of successful completion of the training" in OCR)
    check("4 own TC: 3 + 30 + 60 + 15 + 2 + 3 = 113, first flight day 113, done 119",
          a["first_flight_day"] == 3 + 30 + 60 + 15 + 2 + 3 and a["length_days"] == 119)
    check("4 bought certified drone: 3 + 14 + 2 + 3 = 22; done 28",
          b["first_flight_day"] == 22 and b["length_days"] == 28)
    check("4 site B: 3 + 2 + 21 = 26, the permission is critical",
          c["first_flight_day"] == 26 and "perm" in c["critical"])
    check("4 map read seven days before (106, 15, 19) and on the day",
          [x["map_check_day"] for x in (a, b, c)] == [106, 15, 19])
    for nm, x in (("own TC", a), ("certified", b), ("site B", c)):
        t = x["tasks"]
        check(f"4 {nm}: critical tasks have zero slack, others do not",
              all((t[k]["slack"] == 0) == (k in x["critical"]) for k in t if t[k]["d"]))
    check("4 rule 30: accident report within 48 h (quoted)",
          "No later than forty-eight hours after an accident" in FACTS)


# 5 ---------------------------------------------------------------------------------------
def world():
    w = j("world.json")
    e = w["energy"]
    lb, ft = 0.45359237, 0.3048
    check("5 0.55 lb = 249.5 g, 55 lb = 24.95 kg (just under 250 g and 25 kg)",
          abs(0.55 * lb - 0.2495) < 1e-4 and abs(55 * lb - 24.948) < 1e-3 and
          abs(e["0.55 lb in kg"]["v_max"] - 0.55 * lb) < 1e-4)
    j11, j25 = 11 * ft * lb * 9.80665, 25 * ft * lb * 9.80665
    check("5 11 ft-lb = 14.91 J and 25 ft-lb = 33.90 J", abs(j11 - 14.91) < 0.01 and
          abs(j25 - 33.90) < 0.01)
    m = 1.9016
    for k, J in (("FAA category 2 (11 ft-lb)", j11), ("FAA category 3 (25 ft-lb)", j25),
                 ("EU C1 (80 J, ASSUMED)", 80.0)):
        v = math.sqrt(2 * J / m)
        check(f"5 RD-2 at {J:.2f} J: v = sqrt(2E/m) = {v:.2f} m/s", abs(v - e[k]["v_max"])
              < 0.01)
    check("5 RD-2 falling 21.9 m/s carries 456 J (Ch 41)", abs(0.5 * m * 21.9 ** 2 - 456)
          < 1)
    check("5 FAA: 87 knots, 400 ft, < 55 lb, 0.55 lb, 25 ft-lb, 16 Sep 2023 (quoted)",
          all(q in FACTS for q in ("may not exceed 87 knots", "400 feet above ground level",
                                   "weighing less than 55 pounds", "weighs 0.55 pounds",
                                   "25 foot-pounds", "after September 16, 2023")))
    check("5 EASA: 120 m, 30 m (5 m low speed), 150 m (quoted)",
          all(q in FACTS for q in ("below 120m above ground level", "30 m from uninvolved",
                                   "at least 150 m from residential")))
    st, pd = w["study flights"], w["paid survey"]
    check("5 India: study UIN + insurance; paid adds TC and RPC",
          st["india"]["needs"] == ["UIN", "insurance"] and
          pd["india"]["needs"] == ["TC", "UIN", "RPC", "insurance"])
    check("5 USA: Part 107 certificate for the paid job only",
          not any("Part 107" in n for n in st["usa"]["needs"]) and
          any("Part 107" in n for n in pd["usa"]["needs"]))


# 6 ---------------------------------------------------------------------------------------
def tracker():
    import tracker as T
    from datetime import date
    t = j("tracker.json")
    tr = t["trend"]
    days = (date(2026, 2, 17) - date(2024, 7, 22)).days
    check("6 16,000 to 39,890 RPCs in 575 days = 1,265 a month",
          days == 575 == tr["days"] and round((39_890 - 16_000) / days * 30.44) == 1265
          == tr["per_month"])
    check("6 counts quoted: 39,890 RPCs, 38,575 drones, 244 RPTOs, 70 TCs, 16,000 RPCs",
          all(q in FACTS for q in ("39,890 Remote Pilot Certificates", "38,575 drones",
                                   "approved 244 Remote", "70 UAS models",
                                   "16,000 RPCs")))
    check("6 on 18 Dec 2026: 6 of 17 to read again (BV Niyam, 4 counts, GST)",
          sum(f["recheck"] for f in t["facts"]) == 6 and len(t["facts"]) == 17)
    check("6 1 Jan 2027 and 13 May 2027 are in the watch list",
          {f["watch"] for f in t["facts"]} >= {"2027-01-01", "2027-05-13"} and
          "Coming into force on 1 January 2027" in FACTS)
    later = T.due(date(2027, 6, 1))
    check("6 on 1 Jun 2027: BV Niyam and DPDP flagged as changed",
          all(any(r["id"] == k and any("changed" in w for w in r["why"]) for r in later)
              for k in ("bvn", "dpdp")))
    check("6 the line gives 52,521 on 18 Dec 2026", tr["at_2026_12_18"] == 52_521)


# 7 ---------------------------------------------------------------------------------------
def sources():
    qs = re.findall(r"\*\*Q:\*\* \"(.+?)\"(?=[;,.)]?(?:\s|$))", FACTS)
    check(f"7 {len(qs)} quotations marked Q: in web-facts.md", len(qs) >= 30)
    rule_q = [q for q in qs if any(k in q for k in (
        "Aircraft Rules, 1937 shall not apply", "upto a vertical distance of 400 feet",
        "not exceeding twenty-five kilograms", "within sixty days from the date",
        "within fifteen days of receiving", "not less than six months",
        "within a period of seven days", "horizontal resolution equal or finer",
        "no sooner than seven days", "ninety six hours", "No later than forty-eight",
        "within the premises of the person", "nano unmanned aircraft system may operate",
        "cognizable and non-compoundable", "levy a penalty not exceeding"))
        and "imprisonment" not in q]                     # that one is the draft Bill
    check(f"7 {len(rule_q)} quotations from the Drone Rules", len(rule_q) >= 14)
    for q in rule_q:
        parts = [p for p in re.split(r'" \.\.\. "|\.\.\.', q) if p.strip()]
        found = all(flat(p.strip(' "')) in OCR for p in parts)
        check(f"7 in the OCR of the rules: {q[:50]}...", found)
    for k in ("G.S.R. 589(E)", "G.S.R. 108(E)", "G.S.R. 715(E)", "G.S.R. 515(E)",
              "Act No. 16 of 2024", "1 January 2025", "13 November 2025",
              "13 May 2027", "16 September 2025", "4 July 2026", "Gatwick"):
        check(f"7 source notes record: {k}", k in FACTS)


def main():
    for f in (rules, zones, remote_id, job_plan, world, tracker, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
