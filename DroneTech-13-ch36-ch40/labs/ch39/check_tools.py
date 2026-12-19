"""Section 39.9: check the chapter's numbers against the sources and against each other.

   tools/sitl/venv/bin/python labs/ch39/check_tools.py   # seconds (labs run once)

1  integration order and harness (Lab 39.1)
2  smoke stopper and current-limited supply (Lab 39.2)
3  the bench SITL run: read-back, cross-check, power module, motor test, failsafe (Lab 39.3)
4  first hovers with build mistakes (Lab 39.4)
5  instruments: power-module fit, load cell, scope probe (Lab 39.5)
6  vibration: tap test, VIBE, notch (Lab 39.6)
7  thermal soak and tether (Lab 39.7)
8  the quotations and facts from the sources used in the text
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES, SRC = HERE / "results", HERE / "sources"
AP = ROOT / "tools" / "sitl" / "ardupilot"
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "labs" / "ch11"))
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


# 1 ---------------------------------------------------------------------------------------
def harness():
    plan = j("integration.json")
    pos = {p["n"]: k for k, p in enumerate(plan)}
    bad = [p["n"] for p in plan if any(pos[m] > pos[p["n"]] for m in p["needs"])]
    check("1 integration order: every stage after all it needs", not bad and len(plan) == 13)
    h = j("harness.json")
    import elec as E
    rho_cu = 1.724e-8                              # ohm m at 20 C, annealed copper
    d12 = 0.127e-3 * 92 ** ((36 - 12) / 39)        # AWG diameter formula
    r12 = rho_cu / (math.pi * d12 ** 2 / 4)
    check("1 12 AWG resistance per metre from copper's resistivity", near(r12, E.r_per_m(12),
                                                                          0.03 * r12),
          f"{r12 * 1e3:.2f} mOhm/m")
    main = sum(r for n, r, w in E.PATH if w == "all" and not n.startswith("Battery"))
    br = sum(r for n, r, w in E.PATH if w == "esc")
    drop = main * 40 + br * 10
    check("1 drop XT60 to ESC at the 40 A cap = sum of segments, within R55's 0.25 V",
          near(drop, h["total"]["drop_cap_v"], 1e-6) and drop <= 0.25, f"{drop:.3f} V")
    seg = {r["segment"]: r for r in h["rows"]}
    xt = seg["XT60, 2 contacts"]
    check("1 XT60 pair at the 5 A test reads 5 mV, pass below 7.5 mV",
          near(xt["mv_test"], 5.0, 1e-6) and near(xt["limit_mv"], 7.5, 1e-6))
    tw = h["two_wire"]
    check("1 two-wire meter: its uncertainty is many times the 4 mOhm path",
          tw["uncertainty_ohm"] / (tw["r_path_mohm"] / 1e3) > 50, f"{tw['ratio']:.0f} times")
    b5 = [b for b in h["bad_joint"] if b["r_mohm"] == 5][0]
    check("1 a 5 mOhm joint: 8 W at 40 A (I^2 R)", near(b5["w_cap"], 40 ** 2 * 0.005, 1e-9))


# 2 ---------------------------------------------------------------------------------------
def smoke():
    s = j("smoke.json")
    import smoke_lab as SL
    check("2 bulb: hot/cold resistance = (2850/300)^1.2", near(
        s["bulb"]["r_hot"] / s["bulb"]["r_cold"], (2850 / 300) ** 1.2, 1e-6),
        f"{s['bulb']['r_hot'] / s['bulb']['r_cold']:.1f}")
    # the steady current into a short: bulb temperature where electrical power = radiation
    for watts, key in ((21.0, "short, 21 W bulb"), (55.0, "short, 55 W bulb")):
        SL.BULB["w"] = watts
        lo, hi = 300.0, 4000.0
        for _ in range(80):                                   # bisection on temperature
            t = 0.5 * (lo + hi)
            r = SL.r_bulb(t) + SL.R_BATT + SL.ESR + SL.R_SHORT
            i = SL.V_BATT / r
            if i * i * SL.r_bulb(t) > SL.k_rad() * (t ** 4 - SL.T_AIR ** 4):
                lo = t
            else:
                hi = t
        check(f"2 {key}: current after 1 s = the radiation balance", near(
            s[key]["i_1s"], i, 0.02 * i), f"{s[key]['i_1s']:.2f} vs {i:.2f} A")
    h = s["healthy, 21 W bulb"]
    check("2 healthy drone through the 21 W bulb: no reset, idle near 0.4 A",
          not h["reset"] and 0.3 < h["i_1s"] < 0.5, f"lowest {h['v_min_after_start']:.1f} V")
    need = (SL.P_5V + SL.P_ESC) / SL.V_ON + SL.I_TONE
    check("2 supply at 1 A resets during the tones, at 2 A does not (load + tone vs limit)",
          s["healthy, supply 1 A"]["reset"] and not s["healthy, supply 2 A"]["reset"]
          and 1.0 < need < 2.0, f"need up to {need:.2f} A")
    nb = s["short, no bulb"]
    i_ss = SL.V_BATT / (SL.R_BATT + SL.ESR + SL.R_SHORT)
    check("2 short without a bulb: V / (R_batt + ESR + R_short) flows, hundreds of amperes",
          near(nb["i_1s"], i_ss, 0.01 * i_ss) and nb["peak_a"] > i_ss, f"{nb['i_1s']:.0f} A")


# 3 ---------------------------------------------------------------------------------------
def frame_table(kind):
    src = (AP / "libraries/AP_Motors/AP_MotorsMatrix.cpp").read_text()
    k = src.index(f"case MOTOR_FRAME_TYPE_{kind}:")
    block = src[k:src.index("add_motors", k)]
    rows = re.findall(r"\{\s*(-?\d+),\s*AP_MOTORS_MATRIX_YAW_FACTOR_(CCW|CW),\s*(\d+)\s*\}", block)
    return [(int(a), d, int(o)) for a, d, o in rows]


def bench():
    b = j("bench_sitl.json")
    x, plus = frame_table("X"), frame_table("PLUS")
    order_x = [1 + [o for _, _, o in x].index(s) for s in range(1, 5)]
    order_plus = [1 + [o for _, _, o in plus].index(s) for s in range(1, 5)]
    got = [t["outputs"] for t in b["motor_test"]]
    check("3 motor test A-D moves outputs 1, 4, 2, 3 = ArduPilot's quad X test order",
          got == [[m] for m in order_x] and order_x == [1, 4, 2, 3], f"{got}")
    found = [t["outputs"] for t in b["as_found"]["motor_test"]]
    check("3 as found: the PLUS order 3, 1, 4, 2 with copter.parm's FRAME_TYPE 0",
          found == [[m] for m in order_plus] and b["as_found"]["frame_type"] == 0 and
          (AP / "Tools/autotest/default_params/copter.parm").read_text().startswith(
              "FRAME_TYPE\t0"), f"{found}")
    xa = [a for a, _, _ in x]
    pa = [a for a, _, _ in plus]
    check("3 the + table is the X table turned 45 degrees, same spins",
          all(((p - a) % 360) == 45 for a, p in zip(xa, pa)) and
          [d for _, d, _ in x] == [d for _, d, _ in plus])
    rb = b["readback"]
    check("3 read-back after loading: 0 absent, 0 different", not rb["absent"] and
          not rb["different"] and rb["asked"] > 50, f"{rb['asked']} asked")
    check("3 the old file is caught exactly and the fix reads back clean",
          b["old_file"]["different"] == sorted(b["old_file"]["loaded"]) and
          not b["after_fix"]["absent"] and not b["after_fix"]["different"])
    import bench_sitl as BS
    rows = [(1, "BATT_LOW_MAH 20 %, BATT_CRT_MAH 10 %; FOO_BAR 3"), (2, "FOO_BAR 4.5")]
    real = BS.rd2_rows
    BS.rd2_rows = lambda upto=0: rows
    try:
        got_p = BS.design_log_params({"BATT_LOW_MAH", "BATT_CRT_MAH", "FOO_BAR"})
    finally:
        BS.rd2_rows = real
    check("3 cross-check parser: skips '20 %', keeps the later row's value",
          got_p == {"FOO_BAR": [(1, 3.0), (2, 4.5)]}, f"{got_p}")
    cc = {r["name"]: r for r in b["crosscheck"]}
    before = {r["name"]: r for r in b["crosscheck_before"]}
    check("3 SERVO_BLH_POLES: the log's 12 against the table's 14, then fixed",
          before["SERVO_BLH_POLES"]["state"] == "table, DIFFERS" and
          before["SERVO_BLH_POLES"]["table"] == 14 and cc["SERVO_BLH_POLES"]["table"] == 12 and
          cc["SERVO_BLH_POLES"]["state"] == "table, agrees")
    check("3 every log setting is in the table or the bench file, or excluded with a reason",
          all(r["state"] != "MISSING" and "DIFFERS" not in r["state"] for r in cc.values()),
          f"{len(cc)} settings")
    sitl_src = (AP / "libraries/AP_HAL_SITL/SITL_State_common.cpp").read_text()
    pm = b["power_module"]
    check("3 SITL's brick is 10.1 V/V; PM02's 18.182 reads 16.8 x 18.182/10.1 = 30.24 V",
          "voltage / 10.1f" in sitl_src and near(pm["v_wrong"], 16.8 * 18.182 / 10.1, 0.02),
          f"{pm['v_wrong']:.2f} V")
    check("3 calibration rule new = old x meter / reading restores 10.1 V/V and 16.8 V",
          near(pm["new_mult"], 10.1, 0.01) and near(pm["v_fixed"], 16.8, 0.02))
    ev = (AP / "ArduCopter/events.cpp").read_text()
    rc = b["rc_failsafe"]
    check("3 RC loss on the bench disarms, with ArduCopter's own message",
          rc["armed_before"] and not rc["armed_after"] and
          "Radio Failsafe - Disarming" in rc["texts"] and
          'announce_failsafe("Radio", "Disarming")' in ev)
    sq = b["square"]
    check("3 the survey square flies the same either way (rms within 5 cm)",
          near(sq["as found"]["rms"], sq["fixed"]["rms"], 0.05) and
          sq["fixed"]["frame_type"] == 1, f"{sq['as found']['rms']:.2f} / {sq['fixed']['rms']:.2f} m")
    parm = (RES / "rd2_bench.parm").read_text()
    check("3 bench file written with the R68 notch", "INS_HNTCH_HMNCS 3" in parm and
          "INS_HNTCH_OPTS 2" in parm)


# 4 ---------------------------------------------------------------------------------------
def hover():
    h = {r["case"]: r for r in j("first_hover.json")}
    check("4 correct build: no crash, tilt under 3 degrees", h["ok"]["t_crash"] is None and
          h["ok"]["max_tilt"] < 3)
    fast = [c for c in ("swap13", "board180", "board90") if h[c]["after_lift"] is not None and
            h[c]["after_lift"] < 1.5]
    check("4 swapped motors and a turned board are lost within 1.5 s of lift-off",
          len(fast) == 3, ", ".join(f"{c} {h[c]['after_lift']:.2f} s" for c in fast))
    check("4 a reversed motor spins the drone past 180 deg/s", h["spin1"]["max_yaw_rate"] > 180)
    check("4 the + mixer flies for seconds, wobbling more and more, then comes down tilted",
          h["plus"]["after_lift"] is not None and h["plus"]["after_lift"] > 4 and
          h["plus"]["max_tilt"] > 20, f"{h['plus']['after_lift']:.1f} s")
    d = np.load(RES / "first_hover.npz")
    check("4 saved series agree with the summary", near(d["ok_tilt"][d["ok_alt"] > 0.02].max(),
                                                        h["ok"]["max_tilt"], 1e-6))


# 5 ---------------------------------------------------------------------------------------
def instruments():
    s = j("instruments.json")
    pm = s["power_module"]
    t = pm["true"]
    check("5 fit recovers the module's scale within 1 % and offset within 2 mV",
          near(pm["amp_pervlt"], t["amp_pervlt"], 0.01 * t["amp_pervlt"]) and
          near(pm["amp_offset"], t["amp_offset"], 0.002))
    src = (AP / "libraries/AP_BattMonitor/AP_BattMonitor_Analog.cpp").read_text()
    check("5 ArduPilot's formula I = (V - AMP_OFFSET) x AMP_PERVLT",
          "(_curr_pin_analog_source->voltage_average() - _curr_amp_offset) * _curr_amp_per_volt"
          in src)
    check("5 datasheet scale at 0 A reads offset x 36.364 = 0.45 A",
          near(pm["zero_datasheet"], t["amp_offset"] * 36.364, 1e-9) and
          near(pm["zero_datasheet"], 0.447, 0.001))
    check("5 calibrated mAh error is under a third of the datasheet's",
          abs(pm["mah_err_cal"]) < abs(pm["mah_err_datasheet"]) / 3)
    lc = s["load_cell"]
    # Somigliana (WGS84) normal gravity with the free-air term, independent of the lab's
    phi = math.radians(28.6129)
    gs = 9.7803253359 * (1 + 0.00193185265241 * math.sin(phi) ** 2) / math.sqrt(
        1 - 0.00669437999013 * math.sin(phi) ** 2) - 3.086e-6 * 216
    check("5 local g at Delhi: two gravity formulas agree within 0.0005 m/s^2",
          near(gs, lc["g_local"], 5e-4), f"{gs:.4f} vs {lc['g_local']:.4f}")
    check("5 load-cell U95 at hover below 0.5 %, fit residuals below 1 g",
          lc["U95_pc"] < 0.5 and lc["resid_max_g"] < 1.0, f"{lc['U95_pc']:.2f} %")
    pr = s["probe"]
    d = np.load(RES / "probe.npz")
    t_, v = d["clip_t"], d["clip_scope"]
    sel = (t_ > 30e-9) & (t_ < 200e-9)
    x = v[sel] - 16.8
    zc = np.nonzero(np.diff(np.sign(x)) != 0)[0]
    f_meas = (len(zc) - 1) / 2 / (t_[sel][zc[-1]] - t_[sel][zc[0]])
    check("5 clip lead: the scope rings at 1/(2 pi sqrt(L C)) within 10 %",
          near(f_meas, pr["clip 15 cm"]["f_ring_mhz"] * 1e6, 0.10 * f_meas),
          f"{f_meas / 1e6:.0f} MHz")
    check("5 clip lead overshoots by more than 25 %, ground spring by under 3 %",
          pr["clip 15 cm"]["overshoot_pc"] > 25 and pr["spring 5 mm"]["overshoot_pc"] < 3)


# 6 ---------------------------------------------------------------------------------------
def vibration():
    v = j("vibe.json")
    import vibe_lab as VL
    tp = v["tap"]
    check("6 tap test finds 226 Hz within 0.5 Hz and damping within 10 %",
          near(tp["f1"], 226, 0.5) and near(tp["zeta"], 0.02, 0.002))
    check("6 the 400 Hz phone accelerometer aliases 226 Hz to 400 - 226 = 174 Hz",
          near(tp["f_alias"], 400 - 226, 1.0))
    check("6 R48: hover blade pass 172 Hz below 0.85 f1", tp["r48_pass"] and
          tp["bp_hover"] < 0.85 * tp["f1"])
    t = np.arange(0, 20, 1 / 2000)
    a = 10.0
    vb = VL.vibe(a * np.sin(2 * math.pi * 100 * t))[-4000:].mean()
    check("6 VIBE of a pure 100 Hz sine of amplitude A is close to A/sqrt(2)",
          near(vb, a / math.sqrt(2), 0.03 * a), f"{vb:.2f}")
    b, a_, Q = VL.ap_notch(2000, 86.0)
    _, resp = __import__("scipy.signal", fromlist=["freqz"]).freqz(b, a_, worN=[86.0], fs=2000)
    check("6 ArduPilot notch: -40 dB at the centre, Q 1.71 from FREQ 60 BW 30",
          near(20 * math.log10(abs(resp[0])), -40, 0.5) and near(Q, 1.714, 0.01),
          f"{20 * math.log10(abs(resp[0])):.1f} dB")
    sp = v["spectra"]
    check("6 VIBE: as bought > 15, balanced < 15, loose clamp > 30 (ArduPilot's bands)",
          sp["as bought"]["vibe"] > 15 and sp["balanced"]["vibe"] < 15 and
          sp["loose clamp"]["vibe"] > 30)
    check("6 no clipping at 15.5 g in any build", all(sp[k]["clip"] == 0 and
                                                       sp[k]["peak_g"] < 15.5
                                                       for k in VL.BUILDS))
    check("6 narrower notch (BW 15) halves the phase lag at 10 Hz",
          near(sp["notch_lag_deg_bw15"]["10.0"] / sp["notch_lag_deg"]["10.0"], 0.5, 0.1))
    wp = sp["wrong_poles"]
    check("6 14 poles on a 12-pole motor: rpm 6/7 low, notch depth at 1x under 10 dB",
          near(wp["rpm_seen"], 5152 * 6 / 7, 0.5) and wp["wrong_1x_db"] > -10 and
          wp["right_1x_db"] < -39, f"{wp['wrong_1x_db']:.1f} dB")
    src = (AP / "libraries/Filter/NotchFilter.cpp").read_text()
    check("6 notch equations are ArduPilot's", "powf(10, -attenuation_dB / 40.0f)" in src and
          "log2f(center_freq_hz / (center_freq_hz - bandwidth_hz / 2.0f)) * 2.0f" in src)


# 7 ---------------------------------------------------------------------------------------
def thermal_tether():
    s = j("thermal_tether.json")
    sk = s["soak"]
    check("7 two exponentials predict the final within 1.5 C; one underestimates by > 5 C",
          near(sk["fit2_final"], sk["final_true"], 1.5) and
          sk["final_true"] - sk["fit1_final"] > 5)
    check("7 BEC 2 junction on a 45 C day meets R18 (<= 110 C)", sk["tj_45c"] <= 110)
    for name, r in s["tether"].items():
        check(f"7 {name}: simulated peak within 10 % of the energy estimate",
              near(r["f_sim"], r["f_energy"], 0.10 * r["f_energy"]),
              f"{r['f_sim']:.0f} vs {r['f_energy']:.0f} N")
    m, g = 1.8976, 9.80665
    v = math.sqrt(2 * (35.4 - m * g) / m * 0.4)
    check("7 speed at the snatch = sqrt(2 (T - W)/m x slack)", near(
        s["tether"]["nylon paracord"]["v_tight"], v, 1e-6), f"{v:.2f} m/s")


# 8 ---------------------------------------------------------------------------------------
def sources():
    txt = (SRC / "web-facts.md").read_text()
    for q in (
        "G-switch sensors were in an inverted orientation, per an erroneous design",
        "deleted in favor of drawing inspections",
        "did not verify orientation, only continuity",
        "193 mph (311 kph)",
        "the first\n  motor to the right of straight forward in the case of X configuration",
        "Vibration levels\n  below 30m/s/s are normally acceptable",
        "9N12P",
        "a failure to\n  treat the G-switches as sensors",
        "captured during its\n  descent on a parafoil by a waiting helicopter",
    ):
        check(f"8 source notes contain: {q.split()[0]} ... {q.split()[-1]}", q in txt)


def main():
    for f in (harness, smoke, bench, hover, instruments, vibration, thermal_tether, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
