"""Section 31.9: check the chapter's numbers against the sources and against each other.

    tools/sitl/venv/bin/python labs/ch31/check_tools.py      # a few seconds (labs run once)

 1  the frame file: SITL's power rule (source excerpt), Chapter 23's current against the
    corrected battery current, and the 1.76 power ratio Lab 31.1 measured
 2  the corrected model against Chapters 8 and 14 (hover power, lean, endurance)
 3  wind: the height-profile factor, SITL's turbulence time constant, and the Dryden
    gusts' 1/sqrt(pi) error and its correction
 4  Monte Carlo: percentiles in order, the fit, the rule of three, convergence
 5  GNSS loss without aiding: faster than the wind with the default anchor
 6  the requirement suite: 13 pass, 2 expected failures; Chapter 25's descents fail R32
 7  HITL: message sizes, link loads and the 0.82 deg/ms rule against Chapter 21's model
 8  the twin: drag, the capacity estimate and the failsafe settings it gives
 9  the quotations used in the text are in the saved sources
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
RES, SRC = HERE / "results", HERE / "sources"
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def has(fname, *texts):
    t = (SRC / fname).read_text()
    return all(x in t for x in texts)


def main():
    import rd2_frame as F
    AP = "ardupilot-4.7.3.txt"
    m = j("model.json")

    # 1  frame file
    check("1 SITL: hover power = refCurrent x refVoltage; motor power = factor x thrust",
          has(AP, "float hover_power = model.refCurrent * model.refVoltage;",
              "float power = power_factor * fabsf(motor_thrust);"))
    old, new = F.frame_json(False), F.frame_json()
    check("1 Chapter 23 gave 4 x 6.61 = 26.44 A; the battery's is 4 x 0.567 x 6.61 = 14.99 A",
          old["refCurrent"] == 26.44 and abs(new["refCurrent"] - 14.99) < 0.01,
          f"{old['refCurrent']} -> {new['refCurrent']}")
    ratio = m["hover_ch23_frame"]["power_w"] / m["hover_corrected"]["power_w"]
    check("1 Lab 31.1's hover power ratio = 26.44 / 14.99 = 1.76",
          abs(ratio - 26.44 / 14.99) < 0.02, f"{ratio:.3f}")

    # 2  validation
    p, p14 = m["hover_corrected"]["power_w"], m["ch14"]["p_w"]
    check("2 corrected hover power within 5 % of Chapter 14's", abs(p / p14 - 1) < 0.05,
          f"{p:.1f} W vs {p14:.1f} W")
    lean8 = next(r["lean_deg"] for r in m["sweep"] if r["v"] == 8)
    ch8 = next(r["tilt"] for r in m["ch8"] if r["v"] == 8)
    check("2 lean at 8 m/s within 0.2 deg of Chapter 8 (the frame's fitting point)",
          abs(lean8 - ch8) < 0.2, f"{lean8:.2f} vs {ch8:.2f}")
    scaled = m["ch14"]["t20_min"] * p14 / p
    check("2 endurance to the 20 % return within 2 % of Chapter 14 scaled by the power",
          abs(m["endurance"]["minutes"] / scaled - 1) < 0.02,
          f"{m['endurance']['minutes']:.2f} vs {scaled:.2f} min")
    pw = [r["ratio"] for r in m["sweep"]]
    check("2 SITL's power is flat with speed (thrust only): within 0.5 % to 12 m/s",
          max(pw) - min(pw) < 0.005, f"max {max(pw):.4f}")

    # 3  wind
    w = j("wind.json")
    runs = {r["name"]: r for r in w["runs"]}
    fac = math.sqrt(20 / 60)
    sw = [r["v"] for r in m["sweep"]]
    lean_46 = float(np.interp(8 * fac, sw, [r["lean_deg"] for r in m["sweep"]]))
    check("3 default profile at 20 m: 8 x sqrt(20/60) = 4.62 m/s, and its lean matches",
          abs(runs["8 m/s, default profile"]["lean_mean_deg"] - lean_46) < 0.3,
          f"{runs['8 m/s, default profile']['lean_mean_deg']:.2f} vs {lean_46:.2f} deg")
    tau = -(1 / 1200) / math.log(0.98)
    check("3 SITL turbulence: tau = -(1/1200)/ln 0.98 = 41.2 ms, as measured",
          abs(w["spectra"]["sitl_tau_s"] - tau) < 0.002 and has(AP, "const float iir_coef = 0.98f;"),
          f"{w['spectra']['sitl_tau_s'] * 1000:.1f} ms")
    d = w["dryden_check"]
    check("3 Chapter 20's gusts are 1/sqrt(pi) = 0.564 of the standard, within 3 %",
          all(abs(r / d["one_over_sqrt_pi"] - 1) < 0.03 for r in d["ratio"]),
          ", ".join(f"{r:.3f}" for r in d["ratio"]))
    check("3 corrected gusts within 3 % of the standard's sigma",
          all(abs(a / b - 1) < 0.03 for a, b in zip(d["fixed"], d["theory"])))
    check("3 R35 in steady 8 m/s: lean <= 10 deg and >= 40 % thrust in reserve",
          runs["8 m/s, full strength"]["lean_max_deg"] <= 10
          and runs["8 m/s, full strength"]["reserve_min"] >= 0.4)

    # 4  Monte Carlo
    mc = j("montecarlo.json")
    c = mc["calibrated"]
    check("4 percentiles in order p50 < p90 < p95 < p99 <= max",
          c["p50"] < c["p90"] < c["p95"] < c["p99"] <= c["max"])
    check("4 cheap model fits SITL: R^2 > 0.99, k = 1.18", mc["paired"]["r2"] > 0.99
          and abs(mc["paired"]["k"] - 1.18) < 0.01, f"R2 {mc['paired']['r2']:.4f}")
    check("4 all 30 SITL flights landed", len(mc["sitl"]) == 30
          and all(r["landed"] for r in mc["sitl"]))
    check("4 rule of three: 0 events in n runs -> p < 3/n (95 %); exact for n = 30",
          abs((1 - 3 / 30) ** 30 - 0.05) < 0.01 and abs(-math.log(0.05) - 3) < 0.01)
    cv = {r["n"]: r for r in mc["convergence_p99"]}
    check("4 p99's 95 % range narrows from 30 runs to 10,000",
          (cv[10000]["hi"] - cv[10000]["lo"]) < (cv[30]["hi"] - cv[30]["lo"]) / 5)

    # 5  no aiding
    na = {(r["nse"], r["wind"]): r for r in j("noaid.json")}   # wind from the west
    check("5 default EK3_NOAID_M_NSE: late speed above the 5 m/s wind; 50 m: not",
          na[(10, 5)]["ve_late"] > 5.5 and na[(50, 5)]["ve_late"] < 5.3,
          f"{na[(10, 5)]['ve_late']:.2f}, {na[(50, 5)]['ve_late']:.2f} m/s")
    check("5 the parameter's own description gives the trade",
          has(AP, "Increasing this parameter makes the EKF attitude estimate less sensitive"))

    # 6  suite
    s = j("suite.json")
    v = {t["name"]: t["verdict"] for t in s["tests"]}
    check("6 15 tests: 13 PASS, XFAIL only motor_quad and motor_hexa, no FAIL or XPASS",
          len(v) == 15 and sum(x == "PASS" for x in v.values()) == 13
          and {k for k, x in v.items() if x == "XFAIL"} == {"motor_quad", "motor_hexa"})
    s25 = {t["name"]: t for t in j("suite_ch25.json")["tests"]}
    check("6 with Chapter 25's WP_SPD_DN the mission fails R32 (descent > 1.5 m/s)",
          s25["mission"]["verdict"] == "FAIL"
          and s25["mission"]["evidence"]["max_descent"] > 1.5)
    check("6 with Chapter 25's PILOT_SPD_DN 0 the pilot descends at PILOT_SPD_UP's 2.5 m/s",
          s25["pilot_descent"]["verdict"] == "FAIL"
          and abs(s25["pilot_descent"]["evidence"]["max_descent"] - 2.5) < 0.1
          and has(AP, "If 0 PILOT_SPD_UP value is used."))
    check("6 ArduPilot's own motor test expects only the octocopter to survive",
          has(AP, "we only expect an octocopter to survive ATM"))

    # 7  HITL
    h = j("hitl.json")
    sz = {x["message"]: x["bytes"] for x in h["messages"]}
    check("7 MAVLink 2 sizes 77, 50, 93 B", [sz["HIL_SENSOR"], sz["HIL_GPS"],
                                            sz["HIL_ACTUATOR_CONTROLS"]] == [77, 50, 93])
    per_ms = h["nominal"]["wc"] * 0.001 * 180 / math.pi
    check("7 every link's margin = 52.9 - 0.82 x extra delay, within 0.3 deg",
          all(abs(r["pm_deg"] - (h["nominal"]["pm_deg"] - per_ms * r["extra_ms"])) < 0.3
              for r in h["links"]), f"{per_ms:.3f} deg/ms")
    check("7 115,200 baud cannot carry 400 Hz HITL; 921,600 can",
          [r["fits"] for r in h["links"] if "UART" in r["link"]] == [True, False])

    # 8  twin
    t = j("twin.json")
    b = t["battery"]
    check("8 capacity estimate within 3 % of the aged pack's 7.0 Ah, on the low side",
          0.97 < b["estimate"]["capacity_mah"] / 7000 < 1.0,
          f"{b['estimate']['capacity_mah']:.0f} mAh")
    np_ = b["new_params"]
    check("8 new settings: 20 % and 10 % of BATT_CAPACITY",
          np_["BATT_LOW_MAH"] == round(0.2 * np_["BATT_CAPACITY"])
          and np_["BATT_CRT_MAH"] == round(0.1 * np_["BATT_CAPACITY"]))
    check("8 old settings return with < 10 % truly left; the twin's with > 20 %",
          b["old"]["true_left"] < 0.10 and b["new"]["true_left"] > 0.20,
          f"{b['old']['true_left']:.3f} -> {b['new']['true_left']:.3f}")
    check("8 drag twin's validation fit no closer to k = 1 (drag is not the cause)",
          t["drag"]["validation"]["k"] > 1.15)

    # 9  quotations
    check("9 the opening story's quotations are in the saved web facts",
          has("web-facts.md", "the first phase of descent was carried out smoothly",
              "beyond the designed parameters", "within 500 m of the designated landing site",
              "about 750 meters northwest", "Integrated Cold Test", "Integrated Hot test"))
    check("9 PX4's words on HITL, SIH on hardware and failure injection",
          has("px4-1.18.0.txt", "HITL is [community supported and maintained]",
              "Just set the parameter and reboot.",
              "PX4 may accept a command to set a particular failure mode"))
    check("9 ArduPilot's JSON and MATLAB interface notes",
          has(AP, "This allows matlab breakpoints to work as normal.",
              "The physics backend should listen for incoming messages on port 9002"))

    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
