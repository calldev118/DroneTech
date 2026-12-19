"""Section 40.9: check the chapter's numbers against the sources and against each other.

   tools/sitl/venv/bin/python labs/ch40/check_tools.py   # seconds (labs run once)

1  the test cards' predictions (Lab 40.1)
2  the flight programme in SITL (Lab 40.2)
3  the log doctor: the simulator's faults and ArduPilot's own definitions (Lab 40.3)
4  the crash timeline and the timing model (Lab 40.4)
5  maintenance: pack health, detectors, plan (Lab 40.5)
6  the quotations and facts from the sources used in the text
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
def cards():
    import test_cards as TC
    cs, extra = TC.cards()
    c = {x["id"]: x for x in cs}
    check("1 seven cards in build-up order T1..T7", [x["id"] for x in cs] ==
          [f"T{i}" for i in range(1, 8)])
    d8 = TC.MU * TC.MASS * 8 + 0.5 * TC.RHO * TC.CDA * 64
    check("1 lean at 8 m/s = atan(drag / weight), Chapter 24's drag", near(
        c["T3"]["predict"]["lean at 8 m/s deg"][0], math.degrees(math.atan(d8 / (TC.MASS * 9.81))),
        0.01), f"{math.degrees(math.atan(d8 / (TC.MASS * 9.81))):.2f} deg")
    check("1 Brake prediction: 5^2 / (2 x 9.81 tan 30) = 2.21 m (lean-limited)",
          near(TC.brake_m(5.0), 25 / (2 * 9.81 * math.tan(math.radians(30))), 1e-9))
    check("1 endurance to 20 %: 8.4 Ah x 14.4 V x 0.8 / 218.1 W = 26.6 min",
          near(extra["t_end"], 8.4 * 14.4 * 0.8 / 218.1 * 60, 0.01))
    k = (TC.MASS + TC.PAYLOAD) / TC.MASS
    check("1 payload power: SITL x k, momentum theory x k^1.5", near(
        extra["payload_power_sitl"], 218.1 * k, 0.1) and near(extra["payload_power_real"],
                                                              218.1 * k ** 1.5, 0.1))
    check("1 thrust share: hover output 1,519 us is 0.44 of full thrust",
          near(TC.thrust_share(1519), 0.444, 0.002))
    cfg = src("ArduCopter/config.h")
    check("1 BRAKE_MODE_DECEL_RATE_MSS is 7.50 in ArduCopter 4.7.3",
          re.search(r"BRAKE_MODE_DECEL_RATE_MSS\s+7\.50", cfg) is not None)
    pc = src("libraries/AC_AttitudeControl/AC_PosControl.h")
    check("1 the position controller's horizontal jerk limit defaults to 5 m/s^3",
          re.search(r"POSCONTROL_JERK_NE_MSSS\s+5\.0f", pc) is not None)


# 2 ---------------------------------------------------------------------------------------
def programme():
    r = j("flight_tests.json")
    for cid in ("T1", "T3", "T4", "T5", "T6", "T7"):
        check(f"2 {cid} passes in SITL", r[cid]["_pass"])
    bad = [k for k, v in r["T2"].items() if not k.startswith("_") and not v["ok"]]
    check("2 T2 fails on Brake only (8 m, not 2.2 m)", bad == ["Brake stop distance m"],
          f"{r['T2']['Brake stop distance m']['measured']:.2f} m")
    m = dict((b, a) for a, b in r["marks_A"])
    check("2 the frame is X (FRAME_TYPE 1 in every run's parameter file)", all(
        "FRAME_TYPE 1" in (ROOT / f"tools/sitl/run-ch40/{n}/rd2.parm").read_text()
        for n in ("tests_a", "tests_b", "tests_c", "tests_d")))
    e = r["T3"]["_extra"]
    check("2 drag fit from the speed steps: mu within 10 % of Chapter 24's 0.079",
          near(e["fit_mu"], 0.079, 0.0079), f"mu {e['fit_mu']}, CdA {e['fit_cda']}")
    check("2 drag fit: C_D A within 20 % of Chapter 24's 0.0220", near(e["fit_cda"], 0.022,
                                                                         0.0044))
    check("2 SITL's power stays flat with speed (Chapter 31): within 1 %",
          max(e["power"]) / min(e["power"]) < 1.01)
    x7 = r["T7"]["_extra"]
    t = r["T7"]["minutes to 20 % reserve"]["measured"]
    check("2 straight-line mAh extrapolation is optimistic by more than 5 %",
          x7["extrapolated_min"] / t - 1 > 0.05, f"{x7['extrapolated_min']} vs {t:.2f}")
    check("2 energy extrapolation within 5 %", abs(x7["energy_min"] / t - 1) < 0.05)
    check("2 battery failsafe at 6,720 mAh = 80 % of 8,400", near(x7["mah_at_failsafe"],
                                                                   6720, 2))
    w = r["T5"]
    check("2 R35 in 8 m/s gusty wind: lean <= 10 deg, motors <= 0.6",
          w["_extra"]["max_lean"] <= 10 and w["highest motor thrust share"]["measured"] <= 0.6)
    check("2 T1 learned hover throttle near the frame's 0.42", near(
        r["T1"]["_extra"]["learned_hover"], 0.42, 0.02))
    check("2 marks in order", m["T1 start"] < m["Loiter"] < m["T3 4"] < m["T4 start"] < m["RTL"])


# 3 ---------------------------------------------------------------------------------------
def doctor():
    d = j("doctor.json")
    check("3 the doctor names all nine logs correctly", d["score"] == "9 of 9")
    m = {x["truth"]: x["measured"] for x in d["exams"]}
    check("3 vibration: VIBE above 60 and clipping", m["vibration"]["vibe_p95"] > 60 and
          m["vibration"]["clips"] > 0)
    check("3 healthy: VIBE below 30, no ERR, disarmed on the ground",
          m["healthy"]["vibe_p95"] < 30 and not m["healthy"]["errors"] and
          m["healthy"]["disarmed"])
    check("3 compass: 30-60 % change (ArduPilot's grey zone)",
          30 < m["compass"]["mag_change_pct"] < 60, f"{m['compass']['mag_change_pct']} %")
    k = math.sqrt(6 ** 2 + 6 ** 2 + 12 ** 2)
    check("3 compass: about |(6, 6, 12)| = 14.7 mGauss per amp", near(
        m["compass"]["mag_per_amp"], k, 0.6), f"{m['compass']['mag_per_amp']}")
    dlat = 0.0004 * math.pi / 180 * 6378137
    check("3 GPS glitch: 0.0004 deg of latitude = 44.5 m jump", near(
        m["GPS glitch"]["gps_jump_m"], dlat, 1.0), f"{dlat:.1f} m")
    check("3 pack resistance: healthy 28.1, worn 4 x (within 10 %)",
          near(m["healthy"]["pack_r_mohm"], 28.1, 2.8) and
          near(m["worn pack"]["pack_r_mohm"], 112.4, 11.2))
    check("3 baro drift measured -0.15 m/s against GPS", near(
        m["baro drift"]["baro_gps_slope"], -0.15, 0.01))
    check("3 brown-out: log ends at 10 m, never disarmed",
          m["brown-out"]["alt_at_end"] > 8 and not m["brown-out"]["disarmed"])
    dev = m["weak motor"]["motor_dev_pct"]
    check("3 weak motor 1 works harder, the others share less", dev[0] > 15 and
          all(x < 0 for x in dev[1:]), f"{dev}")
    h = src("libraries/AP_Logger/AP_Logger.h")
    import logread as LR
    enum = dict((int(v), k) for k, v in re.findall(r"\n\s+([A-Z_]+)\s*=\s*(\d+),?", h.split(
        "enum class LogErrorSubsystem")[1].split("};")[0]))
    pairs = {2: "RADIO", 3: "COMPASS", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT",
             8: "FAILSAFE_GCS", 11: "GPS", 12: "CRASH_CHECK", 16: "EKFCHECK",
             17: "FAILSAFE_EKFINAV", 24: "EKF_PRIMARY", 25: "THRUST_LOSS_CHECK",
             29: "FAILSAFE_VIBE"}
    check("3 ERR subsystem numbers match AP_Logger.h", all(enum.get(k) == v
                                                          for k, v in pairs.items()))
    check("3 logread's table uses the same numbers", all(k in LR.SUBSYS for k in pairs))
    sitl = src("libraries/SITL/SITL.cpp") + src("libraries/SITL/SIM_GPS.cpp") + \
        src("libraries/SITL/SITL_Baro.cpp")
    for p in ("VIB_MOT_MULT", "ENGINE_MUL", "ENGINE_FAIL", "MAG_MOT", "GLTCH", "DRIFT",
              "INS_THR_MIN", "NUMSATS"):
        check(f"3 SITL parameter {p} exists in the source", f'"{p}"' in sitl)
    d_h = src("ArduCopter/defines.h")
    cp = src("ArduCopter/Copter.cpp")
    check("3 ATT and RATE at loop rate with ATTITUDE_FAST, at 10 Hz with MED only",
          "SCHED_TASK(loop_rate_logging, LOOP_RATE," in cp and
          "SCHED_TASK(ten_hz_logging_loop,   10," in cp and
          "should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST)" in cp)
    check("3 LOG_BITMASK bit 0 is ATTITUDE_FAST, bit 1 MED", "MASK_LOG_ATTITUDE_FAST          "
          "(1<<0)" in d_h and "MASK_LOG_ATTITUDE_MED           (1<<1)" in d_h)


# 4 ---------------------------------------------------------------------------------------
def crash():
    c = j("crash.json")
    tl = dict(c["sitl"]["timeline"])
    check("4 output 1 saturates within 0.3 s of the fault",
          tl["output 1 at full (>= 1,950 us)"] < 0.3)
    check("4 attitude error over 30 deg within 0.5 s", tl["attitude error over 30 deg"] < 0.5)
    hit = tl["impact (simulator: hit the ground)"]
    check("4 impact after free fall (2.02 s from 20 m) and before 3 s",
          math.sqrt(2 * 20 / 9.81) < hit < 3.0, f"{hit} s")
    check("4 crash check never fired: the pilot's stop disarmed it",
          "pilot: emergency stop" in tl and not any("crash" in k for k in tl))
    cc = src("ArduCopter/crash_check.cpp")
    check("4 crash check needs < 3 m/s/s for 2 s (crash_check.cpp)",
          "CRASH_CHECK_ACCEL_MAX           3.0f" in cc and
          "CRASH_CHECK_TRIGGER_SEC         2" in cc)
    rc = src("libraries/RC_Channel/RC_Channel.h")
    check("4 RC option 31 is the motor emergency stop", "MOTOR_ESTOP =         31" in rc)
    r = c["model"]["results"]
    check("4 model: one frame wrong quadruples the hold wobble",
          r["wrong"]["tilt_std_hold"] > 3 * r["right"]["tilt_std_hold"])
    check("4 model: ignoring the camera stops it, at a cost of drift",
          r["wrong_then_off"]["tilt_std_end"] < 0.1 and
          r["wrong_then_off"]["pos_err_end"] > r["wrong"]["pos_err_end"])
    sw = {(s["h"], s["frames_off"]): s["tilt_std"] for s in c["model"]["sweep"]}
    check("4 model: the higher, the worse (1 frame wrong: 5, 10, 20 m)",
          sw[(5.0, 1)] < sw[(10.0, 1)] < sw[(20.0, 1)])
    check("4 model: softer gains survive the same fault",
          r["soft_gains_wrong"]["tilt_std_hold"] < r["right"]["tilt_std_hold"])


# 5 ---------------------------------------------------------------------------------------
def maintenance():
    m = j("maintenance.json")
    check("5 R64: worn pack retired, healthy kept", m["pack"]["worn pack"]["retire"] and
          not m["pack"]["healthy"]["retire"])
    check("5 limit 1.5 x 28.1 = 42.2 mOhm", near(m["pack"]["limit_mohm"], 42.15, 0.06))
    mc = m["monte_carlo"]
    check("5 CUSUM finds the bearing earlier than 3-sigma (median and p90)",
          mc["cusum"]["median_flight"] < mc["shewhart"]["median_flight"] and
          mc["cusum"]["p90_flight"] < mc["shewhart"]["p90_flight"])
    check("5 pack ageing 0.12 mOhm/cycle reaches 42.2 near cycle 1 + 14.1/0.12",
          abs(m["pack_retire_flight"] - (1 + 14.05 / 0.12)) < 8)
    y = m["year"]
    check("5 a year at 4 x 25 min x 250 days = 416.7 h", near(y["hours"], 416.7, 0.1))


# 6 ---------------------------------------------------------------------------------------
def sources():
    txt = (SRC / "web-facts.md").read_text()
    for q in ("Approximately 54 seconds into the flight, a glitch occurred",
              "roll and pitch excursions of more than 20 degrees",
              "within approximately 16 feet (5 meters)",
              "we stop using navigation camera images during the final phase",
              "snapping all four of them off at their weakest point",
              "you don’t have any black boxes or eyewitnesses",
              "Vibration levels below 30m/s/s are normally acceptable",
              "Below 30% interference is acceptable",
              "three minutes prior to the end of the flight the left ECS malfunctioned",
              "the right governor was demanding 100% power",
              "reduced to 2.6% from an RP",
              "loiter for approximately 600 ms",
              "Twelve seconds had passed from the geofence breach",
              "normalised\n  behaviour to save time",
              "revert to loiter\n  mode thereby excluding the controller throttle setting",
              "Had the height of the geofence been set higher"):
        check(f"6 source notes contain: {q[:40].replace(chr(10) + "  ", " ")}...", q in txt)


def main():
    for f in (cards, programme, doctor, crash, maintenance, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
