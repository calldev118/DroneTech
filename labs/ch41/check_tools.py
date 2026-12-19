"""Section 41.9: check the chapter's numbers against the sources and against each other.

   tools/venv/bin/python labs/ch41/check_tools.py   # seconds (labs run once)

1  SORA 2.5 and the hazard log (Lab 41.1)
2  FMEA and the fault tree (Lab 41.2)
3  the failsafe model, ArduPilot's code and the SITL flights (Lab 41.3)
4  the parachute: SITL, the replica, ArduPilot's code, the canopy (Lab 41.4)
5  reliability numbers, MC/DC and cppcheck (Lab 41.5)
6  signed firmware and the attack tree (Lab 41.6)
7  the quotations and facts from the sources used in the text
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES, SRC = HERE / "results", HERE / "sources"
AP = ROOT / "tools" / "sitl" / "ardupilot"
sys.path.insert(0, str(HERE))
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def src(path):
    return (AP / path).read_text()


# 1 ---------------------------------------------------------------------------------------
def sora():
    import sora as SO
    s = j("sora.json")
    facts = (SRC / "web-facts.md").read_text()
    rows = ["Controlled Ground Area 1 1 2 3 3", "<5 2 3 4 5 6", "<50 3 4 5 6 7",
            "<500 4 5 6 7 8", "<5,000 5 6 7 8 9", "<50,000 6 7 8 9 10"]
    flat = " ".join(facts.split())
    check("1 iGRC table in sora.py matches the source notes, row by row",
          all(r in flat for r in rows) and
          [SO.IGRC[i] for i in range(6)] == [[int(x) for x in r.split()[-5:]] for r in rows])
    check("1 SAIL table matches the notes", all(
        f"{k if k > 2 else '≤2'} {v}" in flat for k, v in SO.SAIL.items()))
    check("1 RD-2 tip to tip 0.318 x sqrt 2 + 0.254 = 0.704 m: the 1 m column",
          near(s["rd2"]["dim_m"], 0.704, 0.001) and s["sora"]["A crop survey"]["column"] ==
          [1, 25])
    a, b, c = (s["sora"][k] for k in ("A crop survey", "B solar-plant inspection",
                                       "C building inspection"))
    check("1 mission A: iGRC 3, ARC-b, SAIL II with or without the parachute",
          a["igrc"] == 3 and a["arc"] == "b" and
          {r["sail"] for r in a["rows"].values()} == {"II"})
    check("1 mission B: controlled ground area iGRC 1, SAIL II", b["igrc"] == 1 and
          b["rows"]["no credit"]["sail"] == "II")
    check("1 mission C: iGRC 5, ARC-c, SAIL IV; with ARC-b and the parachute SAIL III",
          c["igrc"] == 5 and c["arc"] == "c" and c["rows"]["no credit"]["sail"] == "IV" and
          c["rows"]["parachute M2 medium"]["sail_if_arc_b"] == "III")
    check("1 the 250 g rule: RD-1 iGRC 1 everywhere", all(
        s["sora"][k]["rd1_igrc"] == 1 for k in s["sora"]))
    check("1 M1 floor: iGRC 3 with M1(A) high-ish -2 and M1(B) -2 stops at 1",
          SO.final_grc(3, 0, [("M1A", "medium"), ("M1B", "high")]) == 1)
    check("1 adjacent area: 3 min at 23.8 m/s = 4.3 km, so 5 km",
          s["adjacent_km"] == 5.0 and 23.8 * 180 < 5000)
    e = s["energy"]
    check("1 11 ft-lb = 14.91 J; RD-2 must hit at <= 3.96 m/s",
          near(e["limit_J"], 14.91, 0.01) and near(e["v_limit"], 3.96, 0.01))
    check("1 RD-2 at 5 m/s: 23.8 J; at 18 m/s: 308 J", near(e["at_5ms"], 23.8, 0.05) and
          near(e["at_18ms"], 308, 1))
    hz = {h["id"]: h for h in s["hazards"]}
    check("1 hazard log: 7 high before, none high after", sum(
        h["risk"] == "high" for h in s["hazards"]) == 7 and not any(
        h["risk_after"] == "high" for h in s["hazards"]))
    check("1 H1 (falls on a person): S5 x L3 high -> S4 x L2 medium", hz["H1"]["risk"] ==
          "high" and hz["H1"]["risk_after"] == "medium")


# 2 ---------------------------------------------------------------------------------------
def fta():
    import fmea_fta as F
    r = j("fmea_fta.json")
    check("2 RPN = S x O x D for every row", all(
        x["RPN"] == x["S"] * x["O"] * x["D"] for x in r["fmea"]))
    check("2 RPN ranks ESC first, severity ranks motor first",
          r["rank_rpn"][0] == "ESC" and r["rank_severity"][0] == "Motor")
    q = r["quad"]
    check("2 quad: 27 basic events, 23 minimal cut sets (19 single, 4 pairs)",
          q["n_basic"] == 27 and q["n_mcs"] == 23 and q["by_order"]["1"]["count"] == 19 and
          q["by_order"]["2"]["count"] == 4)
    check("2 quad: exact, rare-event and MCUB agree within 0.1 %",
          abs(q["rare"] / q["exact"] - 1) < 1e-3 and abs(q["mcub"] / q["exact"] - 1) < 1e-3,
          f"{q['exact']:.4e}")
    check("2 quad: 1.73e-4 per flight, 1 in 5,781", near(q["exact"], 1.7299e-4, 1e-8) and
          round(q["flights_per_loss"]) == 5781)
    unit = 1 - math.exp(-(2e-5 + 3e-5 + 2e-5) * 0.5)
    check("2 one propulsion unit: 1 - exp(-7e-5 x 0.5) = 3.50e-5", near(unit, 3.4999e-5,
                                                                         1e-8))
    for k in ("quad", "hexa"):
        mc = r[k]["mc_check"]
        sd = math.sqrt(mc["exact"] * (1 - mc["exact"]) / 400_000)
        check(f"2 {k}: Monte Carlo (rates x 100) within 3 sigma of the exact value",
              abs(mc["monte_carlo"] - mc["exact"]) < 3 * sd,
              f"{mc['monte_carlo']:.5f} vs {mc['exact']:.5f}")
    h = r["hexa"]
    check("2 hexa (c 0.95): 4.35e-5, 1 in 22,980, four times better",
          near(h["exact"], 4.3516e-5, 1e-8) and 3.9 < q["exact"] / h["exact"] < 4.0)
    cov = r["hexa_coverage"]
    check("2 hexa with no coverage is worse than the quad", cov["0.0"] > q["exact"])
    check("2 groups: ESCs 35 %, motors 23 %, props 23 % of the quad's risk",
          near(q["groups"]["ESC"], 0.347, 0.002) and near(q["groups"]["MOT"], 0.231, 0.002))
    g = F.tree(4)
    check("2 MOCUS on the quad tree again gives 23 sets", len(F.mocus(g)) == 23)


# 3 ---------------------------------------------------------------------------------------
def failsafe():
    r = j("failsafe.json")
    m18, m26 = r["model"]["18"], r["model"]["26"]
    check("3 model: 1,904 orders from 8 modes", m18["sequences"] == 1904)
    check("3 FS_OPTIONS 18: P1 broken by radio, GCS and battery low in Land",
          set(m18["P1"]) == {"LAND + RC_LOST -> RTL", "LAND + GCS_LOST -> RTL",
                             "LAND + BATT_LOW -> SMART_RTL"})
    check("3 FS_OPTIONS 26: P1 holds", not m26["P1"])
    check("3 P2 and P4 hold for both", not m18["P2"] and not m18["P4"] and not m26["P2"] and
          not m26["P4"])
    check("3 P3: a fence breach after battery critical (both settings)",
          set(m18["P3"]) == {"LAND + FENCE -> RTL"} == set(m26["P3"]))
    ev = src("ArduCopter/events.cpp")
    check("3 events.cpp: radio failsafe 'Continuing Landing' on CONTINUE_IF_LANDING",
          'failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)' in ev and
          'announce_failsafe("Radio", "Continuing Landing")' in ev)
    h = src("ArduCopter/Copter.h")
    check("3 Copter.h: CONTINUE_IF_LANDING = (1<<3), GCS_CONTINUE_IF_PILOT_CONTROL = (1<<4)",
          re.search(r"CONTINUE_IF_LANDING\s+= \(1<<3\)", h) and
          re.search(r"GCS_CONTINUE_IF_PILOT_CONTROL\s+= \(1<<4\)", h))
    parm = (ROOT / "labs/ch25/config/rd2_ardupilot.parm").read_text()
    check("3 RD-2's file today: FS_OPTIONS 18, FS_THR_ENABLE 1, FS_GCS_ENABLE 1",
          "FS_OPTIONS 18" in parm and "FS_THR_ENABLE 1" in parm and "FS_GCS_ENABLE 1" in parm)
    s = r["sitl"]
    check("3 SITL L18: Land -> RTL, climbs from 12 m to 30 m, lands at home",
          s["L18"]["modes"] == ["LAND", "RTL"] and s["L18"]["max_h_after"] >= 29.5 and
          s["L18"]["touchdown_from_home"] < 2)
    check("3 SITL L26: stays in Land, touches down 60 m out",
          s["L26"]["modes"] == ["LAND"] and near(s["L26"]["touchdown_from_home"], 60, 2) and
          any("Continuing Landing" in t for t in s["L26"]["texts"]))
    check("3 SITL BF: battery-critical Land -> RTL after the breach, up to 30 m",
          s["BF"]["modes"] == ["LAND", "RTL"] and s["BF"]["max_h_after"] >= 29.5)


# 4 ---------------------------------------------------------------------------------------
def chute():
    import chute as C
    r = j("chute.json")
    runs = r["runs"]

    def fired(t):
        x = [u for u in runs if u["trigger"] == t]
        return sum(u["bang_s"] is not None for u in x), len(x)
    n, of = fired("auto")                   # chance: the replica fires in half the phases
    check(f"4 auto rule at 400 Hz fired in {n} of {of} (the book's run: 3 of 6; "
          "about half expected)", of == 6)
    check("4 auto rule at 250 Hz fired in 3 of 3", fired("auto250") == (3, 3))
    check("4 sink-rate rule fired in 3 of 3", fired("sink") == (3, 3))
    check("4 fast trigger: released <= 0.25 s, hatch at 0.75 s", all(
        u["release_s"] <= 0.25 and near(u["bang_s"], 0.75, 0.06) for u in runs
        if u["trigger"] == "fast"))
    check("4 CHUTE_DELAY_MS: hatch 0.5 s after release in every run", all(
        near(u["bang_s"] - u["release_s"], 0.5, 0.11) for u in runs if u["bang_s"]))
    a = [u for u in runs if u["trigger"] == "auto" and u["bang_s"]]
    check("4 auto, when it fires: release 1.2 to 1.3 s after the fault", all(
        1.19 <= u["release_s"] <= 1.31 for u in a))
    nf = [u for u in runs if u["trigger"] == "auto" and not u["bang_s"]]
    check("4 auto, not fired: ground at about 22 m/s", all(
        near(u["hit_speed"], 21.9, 0.3) for u in nf))
    rep = r["model"]["replica"]
    check("4 replica: 20 of 40 phases at 400 Hz, 25 of 25 at 250 Hz",
          rep["400"]["fired"] == 20 and rep["250"]["fired"] == 25)
    cc = src("ArduCopter/crash_check.cpp")
    check("4 crash_check.cpp: record at count 1, reset when baro >= start",
          "if (control_loss_count == 1) {\n        baro_alt_start_m = baro_alt_m;" in cc and
          "} else if (baro_alt_m >= baro_alt_start_m) {\n        control_loss_count = 0;" in cc)
    cp = src("ArduCopter/Copter.cpp")
    check("4 Copter.cpp: the rule every loop, the barometer 10 times a second",
          "FAST_TASK(update_land_and_crash_detectors)" in cp and
          re.search(r"SCHED_TASK\(update_altitude,\s+10,", cp))
    pa = src("libraries/AP_Parachute/AP_Parachute.h")
    check("4 AP_Parachute.h: delay 500 ms, alt min 10 m",
          re.search(r"AP_PARACHUTE_RELEASE_DELAY_MS\s+500", pa) and
          re.search(r"AP_PARACHUTE_ALT_MIN_DEFAULT\s+10", pa))
    pc = src("libraries/AP_Parachute/AP_Parachute.cpp")
    check("4 AP_Parachute.cpp: release disarms unless option bit 1",
          "AP::arming().disarm(AP_Arming::Method::PARACHUTE_RELEASE)" in pc)
    m = r["model"]
    area, d = C.canopy_area(5.0)
    check("4 canopy for 5 m/s: 2 x 1.9016 x 9.81 / (1.225 x 1.5 x 25) = 0.812 m², 1.02 m",
          near(area, 0.812, 0.001) and near(d, 1.017, 0.001))
    check("4 canopy for 14.9 J: 3.96 m/s, 1.28 m", near(m["canopy_faa"]["diameter_m"], 1.284,
                                                         0.002))
    mh = m["min_height_5.5ms"]
    check("4 lowest failure height (1 s opening): fast 9.2 m, auto about 22.3 m (moves with "
          f"the phase: {mh['auto']['t_open 1.0']}), sink 28.9 m",
          near(mh["fast"]["t_open 1.0"], 9.2, 0.1) and near(mh["auto"]["t_open 1.0"], 22.3,
                                                            1.0) and
          near(mh["sink"]["t_open 1.0"], 28.9, 0.1))


# 5 ---------------------------------------------------------------------------------------
def reliability():
    from scipy import stats
    import numpy as np
    import reliability as R
    r = j("reliability.json")
    check("5 MTBF 1,200 h / 3 = 400 h; 90 % lower 2 x 1200 / chi2(0.9, 8) = 179.6 h",
          near(r["mtbf"]["lower"], 2400 / stats.chi2.ppf(0.9, 8), 0.01) and
          near(r["mtbf"]["lower"], 179.6, 0.05))
    check("5 zero failures at 90 %: T = 2.303 x MTBF", r["demo"]["MTBF 10,000 h at 90%"] ==
          23026)
    w = r["weibull"]
    t = np.array([x[0] for x in w["data"]])
    f = np.array([x[1] for x in w["data"]])

    def ll(b, e):
        z = (t / e) ** b
        return np.sum(f * (np.log(b / e) + (b - 1) * np.log(t / e))) - np.sum(z)
    best = ll(w["beta"], w["eta"])
    check("5 Weibull MLE: no nearby (beta, eta) has a higher likelihood", all(
        ll(w["beta"] * a, w["eta"] * b) <= best + 1e-9 for a in (0.97, 1, 1.03)
        for b in (0.97, 1, 1.03)))
    check("5 Weibull: 5 of 20 failed; B10 = eta (ln 1/0.9)^(1/beta)", w["failed"] == 5 and
          near(w["b10"], w["eta"] * math.log(1 / 0.9) ** (1 / w["beta"]), 1e-6))
    g = r["growth"]
    ti = np.array(g["times"])
    check("5 Crow-AMSAA: beta = n / sum ln(T / t_i)", near(
        g["beta"], len(ti) / np.sum(np.log(g["T"] / ti)), 1e-9))
    check("5 MC/DC: 5 requirement tests 21 of 30 outcomes, 15 tests 30 of 30",
          r["mcdc"]["requirements"]["covered"] == 21 and r["mcdc"]["mcdc"]["covered"] == 30
          and r["mcdc"]["mcdc"]["outcomes"] == 30 and r["mcdc"]["mcdc"]["tests"] == 15)
    check("5 the C copy agrees with the replica's rule: test 2 releases (3), test 5 resets (2)",
          r["mcdc"]["requirements"]["outputs"][1].split()[0] == "3" and
          r["mcdc"]["requirements"]["outputs"][4].split()[0] == "2")
    cp = r["cppcheck"]
    check("5 cppcheck: nothing in chute_rule.c or in crash_check.cpp itself",
          cp["rule"]["findings_in_file"] == 0 and cp["crash_check"]["findings_in_file"] == 0)
    check("5 the C copy's MC/DC set has n + 1 tests per decision at most", len(
        R.REQ + R.MCDC_EXTRA) <= sum(n + 1 for n in (1, 1, 1, 2, 3, 1, 1, 1, 1, 1, 1)))


# 6 ---------------------------------------------------------------------------------------
def cyber():
    import cyber as CY
    r = j("cyber.json")
    s = r["signing"]
    check("6 Python EdDSA (BLAKE2b) = Monocypher's own signature, byte for byte",
          s["identical"] and s["python_verify"])
    expect = {"signed image": "OK", "one bit changed in the code": "BAD verification",
              "board id changed": "BAD verification",
              "git hash in the descriptor changed": "OK",
              "signed with another key": "BAD verification",
              "older firmware, signed with the same key": "OK",
              "signature removed (length 0)": "BAD signature length 0"}
    check("6 the seven cases give the expected verdicts", s["cases"] == expect)
    cf = src("libraries/AP_CheckFirmware/AP_CheckFirmware.cpp")
    body = cf[cf.index("static check_fw_result_t check_firmware_signature"):
              cf.index("static check_fw_result_t check_good_firmware_signed")]
    check("6 AP_CheckFirmware: length 72 and version 30437 checked, no version comparison",
          "ad->signature_length != 72" in body and "30437LLU" in body and
          "version_major" not in body)
    check("6 AP_CheckFirmware: all-zero keys let any firmware run",
          "if (all_zero_public_keys()) {\n        return check_fw_result_t::CHECK_FW_OK;" in cf)
    mh = src("libraries/AP_CheckFirmware/monocypher.h")
    check("6 Monocypher 3.1.2 in ArduPilot's tree", "Monocypher version 3.1.2" in mh)
    msf = src("Tools/scripts/signing/make_secure_fw.py")
    check("6 make_secure_fw.py: version 30437, descriptor 92 bytes, '<IQ64s'",
          "sig_version = 30437" in msf and "desc_len = 92" in msf and '"<IQ64s"' in msf)
    check("6 the curve: d = -121665/121666, base point y = 4/5", near(
        CY.BY * 5 % CY.P, 4, 0) and (CY.D * 121666 + 121665) % CY.P == 0)
    a = r["attack"]
    check("6 attack tree: cheapest Rs 0 (Wi-Fi) before, Rs 1.015 lakh (binding phrase) after",
          a["cheapest_before"][0] == 0 and a["cheapest_after"][0] == 101500 and
          a["cheapest_after"][1] == ["ExpressLRS receiver", "know the binding phrase"])
    check("6 STRIDE: 7 parts, every part has at least one control",
          len(r["stride"]) == 7 and all(x["control"] for x in r["stride"]))


# 7 ---------------------------------------------------------------------------------------
def sources():
    txt = " ".join((SRC / "web-facts.md").read_text().split())
    for q in ("considered to have an iGRC of 1 regardless of population density",
              "Maximum distance between blade tips for multi-copters",
              "the final GRC cannot be reduced to a value lower than the lowest value",
              "approximately a factor of 10 (90% reduction)",
              "A final GRC higher than 7 is out of the scope of SORA",
              "the distance flown in 3 minutes at maximum speed of the UA",
              "applicable to level A software only",
              "a minimum of n+1 test cases for a decision with n inputs",
              "DO-178C, was published in 2011",
              "active failures and latent conditions",
              "the holes in many layers momentarily line up",
              "All 189 passengers and crew on board died",
              "All 157 passengers and crew on board died",
              "(as measured by either AOA sensor)",
              "about 20° higher than the right AOA sensor",
              "more than 20 times over the next 6 minutes",
              "obstruction of the Pitot probes by ice crystals",
              "The crew’s failure to diagnose the stall situation",
              "11 foot-pounds of kinetic energy",
              "Weighs 0.55 pounds or less",
              "must all be true for a full 1 second",
              "30 degrees off from the target lean angle",
              "only firmware signed with one of the public-private key pairs",
              "normally up to two are allowed for your use",
              "\"Public Domain.\""):
        check(f"7 source notes contain: {q[:46]}...", q in txt)


def main():
    for f in (sora, fta, failsafe, chute, reliability, cyber, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
