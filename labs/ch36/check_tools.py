"""Section 36.11: check the chapter's numbers against the sources and against each other.

   tools/sitl/venv/bin/python labs/ch36/check_tools.py      # a second (labs run once)

1  sizing: mass, wing loading, stall, the constraint diagram, performance (Lab 36.1)
2  the survey plan: GSD, footprint, lines, photos, turns, wind (Lab 36.1)
3  the vortex lattice: validation, span loading, neutral point, trim (Lab 36.2)
4  lateral stability: dihedral, spiral, Dutch roll (Lab 36.2)
5  control surfaces: roll rate, elevator, rudder, hinge moments, servos (Lab 36.3)
6  the reflexed airfoil and the flying wing (Lab 36.4)
7  ArduPlane SITL: TECS, line tracking, landing (Lab 36.5)
8  launch and recovery (Lab 36.6)
9  the quotations and facts from the web used in the text are in the saved sources
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
OK = []
G0 = 9.80665
RHO = 1.225


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def sizing():
    s = j("sizing.json")
    m = sum(v for _n, _old, v in s["budget"])
    check("1 the mass budget adds up to 3.188 kg", near(m, s["mass"], 0.001), f"{m:.3f}")
    ws = s["mass"] * G0 / 0.5
    check("1 wing loading 62.5 N/m^2 on 0.50 m^2", near(ws, 62.5, 0.1), f"{ws:.2f}")
    vs = math.sqrt(2 * ws / (RHO * 1.2))
    p = s["perf_v2"]
    check("1 stall speed with CLmax 1.2 is 9.2 m/s", near(vs, p["v_stall"], 0.05), f"{vs:.2f}")
    check("1 the floor 1.3 Vs = 11.96 m/s", near(1.3 * p["v_stall"], p["v_min_cmd"], 0.02))
    cl = ws / (0.5 * RHO * 16**2)
    cd = 0.027 + cl**2 / (math.pi * 0.85 * 8)
    pb = 0.5 * RHO * 16**3 * 0.5 * cd / (0.73 * 0.85)
    check("1 battery power at 16 m/s from the polar", near(pb, p["p_batt_16"], 0.3), f"{pb:.1f}")
    t = 0.8 * 3 * 64.8 / pb * 60
    check("1 endurance 134 min on 80 % of 3 x 64.8 Wh", near(t, p["endurance_16_min"], 0.6))
    check("1 range = endurance x 16 m/s", near(t * 60 * 16 / 1000, p["range_16_km"], 0.4))
    ld = 1 / (2 * math.sqrt(0.027 / (math.pi * 0.85 * 8)))
    check("1 best L/D = 1/(2 sqrt(CD0 k)) = 14.0", near(ld, p["ld_max"], 0.1), f"{ld:.2f}")
    vmd = math.sqrt(2 * ws / (RHO * math.sqrt(0.027 * math.pi * 0.85 * 8)))
    check(
        "1 the minimum-drag speed lies below the 1.3 Vs floor", vmd < p["v_min_cmd"], f"{vmd:.1f}"
    )
    check("1 lighter: endurance up from 128 to 134 min", s["perf_350"]["endurance_16_min"] < t)
    r = (16**2) / (G0 * math.tan(math.radians(35)))
    check("1 turn radius at 35 deg and 16 m/s is 37.3 m", near(r, p["turn_r_35"], 0.1))
    tas = 16 / math.sqrt((1 - 2.25577e-5 * 2500) ** 4.2559)
    check("1 16 m/s IAS at 2,500 m is 18.1 m/s true", near(tas, s["v_tas_2500"], 0.1), f"{tas:.2f}")
    check(
        "1 every power need is below the climb point",
        max(s["need"].values()) == s["need"]["climb 2.5 m/s at 16 m/s"],
    )


def survey():
    v = j("sizing.json")["survey"]
    gsd = 3.92e-6 * 120 / 0.020 * 100
    check("2 GSD = p h / f = 2.35 cm", near(gsd, v["gsd_cm"], 0.01), f"{gsd:.3f}")
    fw, fl = 6000 * gsd / 100, 4000 * gsd / 100
    check(
        "2 footprint 141.1 x 94.1 m",
        near(fw, v["footprint_m"][0], 0.1) and near(fl, v["footprint_m"][1], 0.1),
    )
    check("2 70 % side overlap: lines 42.3 m apart", near(0.3 * fw, v["spacing_m"], 0.05))
    check("2 80 % forward overlap: a photo every 18.8 m", near(0.2 * fl, v["trigger_m"], 0.05))
    check("2 ... every 1.18 s at 16 m/s", near(0.2 * fl / 16, v["photo_interval_s"], 0.01))
    check("2 blur at 1/1,000 s is 0.68 px", near(16e-3 / (gsd / 100), v["blur_px_1000"], 0.01))
    check(
        "2 a U-turn to the next line would need less than the 37.3 m radius",
        v["spacing_m"] / 2 < v["turn_r_35"],
    )
    b = math.degrees(math.atan(16**2 / (G0 * v["turn_r"])))
    check("2 skip a line: radius 42.3 m at 31.7 deg", near(b, v["turn_bank"], 0.1), f"{b:.1f}")
    for lead, ha in (("450", 313), ("150", 386)):
        eff = 1000 / (1000 + int(lead) + math.pi * 42.3)
        area = 122 * 60 * 16 * eff * 42.3 / 1e4
        check(
            f"2 lead-in {lead} m: efficiency and hectares",
            near(eff, v["cases"][lead]["efficiency"], 0.002) and near(area, ha, 1.5),
            f"{eff:.3f} {area:.0f}",
        )
    c = math.degrees(math.asin(4 / 16))
    check("2 crab in a 4 m/s crosswind is 14.5 deg", near(c, v["wind"]["4.0"]["crab_deg"], 0.05))


def vlm():
    a = j("aero.json")
    p1 = a["part1"]
    ar = 8.0
    hel = 2 * math.pi * ar / (2 + math.sqrt(ar**2 + 4))
    check(
        "3 rectangular wing: slope 3 to 7 % below Helmbold's elliptical 4.91",
        0.93 < p1["cla"] / hel < 0.97,
        f"{hel:.3f}",
    )
    check(
        "3 the book's lattice agrees with AeroSandbox within 0.5 %",
        near(p1["cla"], p1["asb_cla"], 0.005 * p1["cla"]),
    )
    check(
        "3 a flat rectangular wing has e close to 1 (inviscid)", 0.95 < p1["e"] < 1.02, f"{p1['e']}"
    )
    p2 = a["part2"]
    check("3 rectangular wing: section lift peaks at the root", p2["rectangular"]["y_peak"] < 0.05)
    check("3 taper 0.5 moves the peak outboard (y > 0.4 m)", p2["tapered"]["y_peak"] > 0.4)
    check(
        "3 3 deg washout lowers the tip's lift",
        p2["washout"]["cl_tip"] < p2["rectangular"]["cl_tip"],
    )
    p3 = a["part3"]
    sm = -p3["cma_vlm"] / p3["cla"]
    check(
        "3 static margin from the lattice = -Cma/CLa = 0.1595",
        near(sm, p3["sm_vlm"], 0.001),
        f"{sm:.4f}",
    )
    check("3 the fuselage correction takes 3 % off it", near(p3["sm_vlm"] - p3["sm"], 0.03, 0.001))
    np_mm = 76.0 + p3["sm"] * 250
    check(
        "3 NP = CG 76 mm + SM x 250 mm = 108.4 mm", near(np_mm, p3["x_np_mm"], 0.5), f"{np_mm:.1f}"
    )
    cl = 3.188 * G0 / 0.5 / (0.5 * RHO * 256)
    check("3 trim CL at 16 m/s is 0.399", near(cl, p3["cl_trim"], 0.002), f"{cl:.4f}")
    ev = p3["elev_vs_speed"]
    check(
        "3 trim elevator rises with speed (stable)",
        ev["12.5"] < ev["16.0"] < ev["20.0"] < ev["25.0"],
    )


def lateral():
    lat = j("aero.json")["lateral"]
    clb = [lat[k]["Cl_b"] for k in ("0.0", "3.0", "6.0")]
    check("4 dihedral makes Cl_beta more negative", clb[0] > clb[1] > clb[2], f"{clb}")
    d = (clb[2] - clb[0]) / 6
    check("4 about -0.015 per degree of dihedral", near(d, -0.0153, 0.002), f"{d:.4f}")
    check(
        "4 the spiral is stable only at 6 deg",
        [lat[k]["spiral_stable"] for k in ("0.0", "3.0", "6.0")] == [False, False, True],
    )
    t2 = math.log(2) / lat["3.0"]["spiral_root"]
    check(
        "4 at 3 deg the spiral doubles in 14.9 s",
        near(t2, lat["3.0"]["spiral_time"], 0.1),
        f"{t2:.1f}",
    )
    z = [lat[k]["dutch_zeta"] for k in ("0.0", "3.0", "6.0")]
    check("4 more dihedral, less Dutch-roll damping", z[0] > z[1] > z[2], f"{z}")
    for k in ("0.0", "3.0", "6.0"):
        L = lat[k]
        crit = L["Cl_b"] * L["Cn_r"] - L["Cn_b"] * L["Cl_r"]
        check(
            f"4 spiral criterion at {k} deg (sign as the root)",
            (crit > 0) == L["spiral_stable"],
            f"{crit:.5f}",
        )


def surfaces():
    s, a = j("surfaces.json"), j("aero.json")
    eff = s["eff"]
    check("5 flap effectiveness 0.5/0.66", near(eff, 0.5 / 0.66, 0.001))
    cla, clp = abs(a["controls"]["ail"]["Cl"]) * eff, abs(a["lateral"]["3.0"]["Cl_p"])
    for deg in (10, 15, 20):
        h = cla * math.radians(deg) / clp
        check(
            f"5 pb/2V at {deg} deg",
            near(h, s["ailerons"][f"16 m/s, {deg} deg"]["pb2v"], 0.002),
            f"{h:.3f}",
        )
    p = 0.132 * 2 * 16 / 2.0
    check(
        "5 121 deg/s at 16 m/s and 15 deg",
        near(math.degrees(p), 121, 1.5),
        f"{math.degrees(p):.0f}",
    )
    p3 = a["part3"]
    q = 0.5 * RHO * 9.2**2
    cl = 3.188 * G0 / 0.5 / q
    cma = -0.1295 * p3["cla"]
    cle, cme = p3["cl_de"] * eff, p3["cm_de"] * eff
    de = (cl - p3["cl0"] - p3["cla"] * (-p3["cm0"] / cma)) / (cle - p3["cla"] * cme / cma)
    check(
        "5 elevator to stall at the nominal CG is -7.7 deg",
        near(math.degrees(de), s["elevator"]["nominal 76 mm"]["elev_deg"]["9.2"], 0.15),
        f"{math.degrees(de):.2f}",
    )
    check(
        "5 the forward CG needs the full -12 deg",
        near(s["elevator"]["forward 64 mm"]["elev_deg"]["9.2"], -12.0, 0.05),
    )
    b = abs(a["controls"]["rud"]["Cn"]) * eff * 20 / a["lateral"]["3.0"]["Cn_b"]
    check(
        "5 full rudder holds 14.6 deg of sideslip",
        near(b, s["rudder"]["beta_full_rudder_deg"], 0.1),
        f"{b:.2f}",
    )
    h = s["hinge"]["ail"]
    ch = (abs(h["ch_delta"]) * math.radians(15) + abs(h["ch_alpha"]) * math.radians(4)) * eff
    H = ch * 0.5 * RHO * 27.5**2 * h["area_m2"] * h["chord_m"]
    check(
        "5 aileron hinge moment at 27.5 m/s is 0.14 N m",
        near(H, s["servos"]["ail"]["hinge_Nm"], 0.005),
        f"{H:.4f}",
    )
    kg = H * 12 / 16 / G0 * 100
    check(
        "5 ... 1.07 kg cm at the servo through 12/16 mm",
        near(kg, s["servos"]["ail"]["servo_kgcm"], 0.02),
        f"{kg:.2f}",
    )
    check("5 the 17 g servo has twice that", 3.5 >= s["servos"]["ail"]["need_kgcm"])
    check(
        "5 servo travel 15 x 16/12 = 20 deg",
        near(15 * 16 / 12, s["servos"]["ail"]["servo_throw_deg"], 0.01),
    )


def wing():
    w = j("wing.json")
    check(
        "6 thin-airfoil theory: plain parabola cm = -0.094",
        near(w["thin"]["cm_k0"], -0.0942, 0.0005),
    )
    check("6 XFOIL's reflex needs a larger k than theory", w["k"] > w["k_thin"])
    check("6 designed airfoil has cm = 0 in XFOIL", abs(w["cm_design_xfoil"]) < 0.002)
    x = 0.22
    z = w["h"] * x * (1 - x) * (1 - w["k"] * x)
    check("6 max camber 1.2 % near 22 % chord", near(z, w["max_camber"], 0.0006), f"{z:.4f}")
    check("6 the reflex starts at x = 1/k = 52 %", near(1 / w["k"], 0.525, 0.005))
    p = w["polars"]
    check(
        "6 reflex costs L/D at cl 0.4 (31.8 vs 43.3)", p["RD3-R10"]["ld_04"] < p["SD7037"]["ld_04"]
    )
    fw = w["flying_wing"]
    cg = fw["SD7037, washout 0"]["x_np_mm"] - 0.08 * w["mac"] * 1000
    check(
        "6 RD-3W CG at an 8 % margin: 252.4 mm",
        near(cg, fw["SD7037, washout 0"]["x_cg_mm"], 0.2),
        f"{cg:.1f}",
    )
    check(
        "6 reflex cuts the trim elevon from -15.4 to -4.3 deg",
        abs(fw["RD3-R10, washout 0"]["elevon_deg"])
        < abs(fw["SD7037, washout 0"]["elevon_deg"]) / 3,
    )
    check(
        "6 washout cuts it further",
        abs(fw["RD3-R10, washout 3"]["elevon_deg"]) < abs(fw["RD3-R10, washout 0"]["elevon_deg"]),
    )
    e1, e2 = fw["SD7037, washout 0"]["e"], fw["RD3-R10, washout 0"]["e"]
    check("6 the reflexed wing keeps its span efficiency", e2 > 0.9 > 0.6 > e1)
    sp = w["short_period"]
    check(
        "6 the flying wing's short period is faster", sp["rd3w"]["period_s"] < sp["rd3"]["period_s"]
    )
    check("6 ... and less damped", sp["rd3w"]["zeta"] < sp["rd3"]["zeta"])


def sitl():
    r = j("sitl.json")
    t = r["tecs"]
    check(
        "7 every climb reaches 90 % within 18 s",
        all(t[f"w{w} to 140"]["t90_s"] < 18 for w in (0, 1, 2)),
    )
    check(
        "7 w = 0 lets the speed sag most in the climb",
        t["w0 to 140"]["v_min"] < min(t["w1 to 140"]["v_min"], t["w2 to 140"]["v_min"]),
    )
    check("7 ... and stays above AIRSPEED_MIN 12", t["w0 to 140"]["v_min"] > 12.0)
    check(
        "7 w = 1 stays within 1.2 m/s of 16 in the climb",
        14.8 < t["w1 to 140"]["v_min"] and t["w1 to 140"]["v_max"] < 17.2,
    )
    check(
        "7 the throttle closes in every descent",
        all(t[f"w{w} to 100"]["thr_min"] == 0 for w in (0, 1, 2)),
    )
    check(
        "7 w = 0 dives fastest",
        t["w0 to 100"]["v_max"] > t["w1 to 100"]["v_max"] > t["w2 to 100"]["v_max"],
    )
    s17, s12, s450 = r["survey-17-150"], r["survey-12-150"], r["survey-17-450"]
    crab = math.degrees(math.asin(6 / 16))
    check(
        "7 crab near asin(6/16) = 22 deg on every line",
        all(near(abs(v["crab_deg"]), crab, 1.2) for v in s17["lines"].values()),
        f"{crab:.1f}",
    )
    w17 = max(v["max"] for v in s17["lines"].values())
    check(
        "7 period 17, 150 m: worst 3.2 m, 2.2 % of the footprint",
        near(w17, 3.16, 0.05) and w17 / 141.1 < 0.025,
    )
    check(
        "7 period 12 stays within 2 m everywhere",
        all(v["within2_from"] == 0 for v in s12["lines"].values()),
    )
    check(
        "7 a 450 m lead-in stays within 0.5 m", max(v["max"] for v in s450["lines"].values()) < 0.5
    )
    check("7 ... but the flight is 127 s longer", near(s450["flight_s"] - s17["flight_s"], 127, 2))
    L1 = 0.3183099 * 0.75 * 17 * 15.4
    check("7 L1 distance at period 17 is 62.5 m", near(L1, 62.5, 0.1), f"{L1:.1f}")
    lt = s17["landing"]
    check("7 soft touchdown, nose up", lt["sink"] < 0.7 and lt["pitch"] > 0)
    check("7 touchdown 31 m short of the LAND point", near(lt["e"], 31.4, 1.0))
    check(
        "7 the flare at 3 m reported by ArduPlane",
        any("Flare 3.0m" in m for m in s17["flare_texts"]),
    )
    check("7 every run launched at the first attempt", all(r[k]["launch_attempts"] == 1 for k in r))
    bank = math.degrees(math.atan(22**2 / (G0 * 42.3)))
    check("7 a downwind turn of 42.3 m radius needs 49 deg", near(bank, 49.4, 0.3), f"{bank:.1f}")


def launch():
    r = j("launch.json")
    h = r["hand"]
    check("8 an 8 m/s throw stalls and crashes", h["8"]["crashed"])
    check(
        "8 10 m/s is the slowest throw without a stall",
        h["10"]["alpha_max"] < 9.0 < h["9"]["alpha_max"],
    )
    m, W = r["mass"], r["mass"] * G0
    e = 0.5 * m * 14**2 + W * 3 * math.sin(math.radians(10))
    lb = r["launchers"]["bungee 3 m rail"]
    check(
        "8 bungee energy 329 J for 14 m/s on a 3 m rail", near(e, lb["energy_J"], 0.5), f"{e:.1f}"
    )
    pk = e / 3 / 0.75 / W
    check("8 bungee peak 4.67 g", near(pk, lb["a_peak_g"], 0.02), f"{pk:.2f}")
    cat = 14**2 / 6 / G0 + math.sin(math.radians(10))
    check(
        "8 catapult 3.5 g on 3 m", near(cat, r["launchers"]["catapult 3 m rail"]["a_peak_g"], 0.02)
    )
    rec = r["recovery"]
    sl = 11.96**2 / (2 * 0.4 * G0)
    check(
        "8 belly slide 18.2 m on grass", near(sl, rec["belly, wind 0"]["slide_m"], 0.1), f"{sl:.1f}"
    )
    gl = math.degrees(math.atan(1 / 14.03))
    check(
        "8 best glide with the motor idle is 4.1 deg",
        near(gl, rec["approach"]["best_glide_deg"], 0.05),
    )
    d = 30 / math.tan(math.radians(4))
    check("8 4 deg approach from 30 m: 429 m", near(d, rec["approach"]["distance_from_30m"], 0.5))
    A = 2 * W / (RHO * 1.5 * 25)
    check(
        "8 parachute for 5 m/s: 1.36 m^2",
        near(A, rec["parachute 5 m/s"]["area_m2"], 0.01),
        f"{A:.3f}",
    )
    check(
        "8 ... lands like a 1.27 m drop",
        near(25 / (2 * G0), rec["parachute 5 m/s"]["like_drop_m"], 0.01),
    )
    z = 27.8 / 0.5
    check(
        "8 Zipline's 100 km/h in half a second is 5.7 g", near(z / G0, 5.67, 0.03), f"{z / G0:.2f}"
    )


def sources():
    txt = "\n".join(p.read_text() for p in sorted(SRC.glob("*.md")))
    for q in (
        "HP03-2",
        "13-meter-long electric catapult",
        "ALT_SLOPE_MIN",
        "LAND_WIND_COMP",
        "SPE_weighting",
        "0.3183099",
        "TKOFF_THR_MINACC",
        "NPFG_PERIOD 10.0",
        "Lambregts",
        "On Flying Backwards",
        "SIM_WIND_T",
    ):
        check(f"9 source notes contain: {q}", q in txt)


def main():
    for f in (sizing, survey, vlm, lateral, surfaces, wing, sitl, launch, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
