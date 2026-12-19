"""Section 35.8: check the chapter's numbers against the sources and against each other.

    tools/sitl/venv/bin/python labs/ch35/check_tools.py      # a second (labs run once)

 1  the sensor: photon transfer, exposure and blur, rolling shutter (Lab 35.1)
 2  optics: IFOV, GSD, field of view, the IEC height, focus (Worked example 35.4)
 3  the survey: the plan, the mission check, the SITL flights, the geotags (Lab 35.2)
 4  the video: bit rate, quality and the key-frame burst (Lab 35.2)
 5  the gimbal: the four mounts and the imbalance (Lab 35.3)
 6  thermal: radiometry, spot size, smear, the inspection plan (Lab 35.4)
 7  NDVI: the data's scaling, the maps, mixed pixels, calibration (Lab 35.5)
 8  spraying and dropping (Lab 35.6)
 9  integration: mass, balance, legs, propellers, compass (Lab 35.7)
10  the quotations and facts from the web used in the text are in the saved sources
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
sys.path.insert(0, str(HERE))
import payload as P  # noqa: E402

OK = []
G0 = 9.80665


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def sensor():
    s = j("sensor.json")
    p, e, r = s["ptc"], s["exposure"], s["rolling"]
    check(
        "1 photon transfer finds the gain within 1 %",
        near(p["gain_fit"], 0.25, 0.0025),
        f"{p['gain_fit']}",
    )
    rq = math.hypot(p["truth"]["read_e"], 1 / math.sqrt(12) / p["truth"]["gain"])
    check(
        "1 read noise = true read noise with the ADC's 1/sqrt(12) DN added",
        near(p["read_e_fit"], rq, 0.06),
        f"{p['read_e_fit']} vs {rq:.2f}",
    )
    dr = 20 * math.log10(p["full_well_fit"] / p["read_e_fit"])
    check(
        "1 dynamic range = 20 log(full well / read noise)", near(dr, p["dr_db"], 0.15), f"{dr:.2f}"
    )
    t = 2.8**2 / 2**15
    check(
        "1 sunny exposure t = N^2 / 2^EV at f/2.8",
        near(e["cases"]["sun"]["t_s"], t, 1e-9),
        f"1/{1 / t:.0f}",
    )
    b = 5 * e["cases"]["overcast"]["t_s"] / (e["gsd_vis_cm"] / 100)
    check(
        "1 blur = v t / GSD (overcast, 5 m/s)",
        near(b, e["cases"]["overcast"]["blur_5"], 0.01),
        f"{b:.2f}",
    )
    st = 5 * r["readout_ms"] / 1000 / (e["gsd_vis_cm"] / 100)
    check(
        "1 rolling-shutter stretch = v x readout / GSD",
        near(st, r["stretch_px_5"], 0.1),
        f"{st:.1f}",
    )
    lean = 1920 * math.radians(r["yaw_in_readout_deg"])
    check(
        "1 yaw lean at the frame edge = 1,920 px x angle",
        near(lean, r["yaw_lean_px"], 0.1),
        f"{lean:.1f}",
    )
    fr = r["vib_hz"] / r["iso_fn_hz"]
    z = 0.1
    T = math.sqrt((1 + (2 * z * fr) ** 2) / ((1 - fr**2) ** 2 + (2 * z * fr) ** 2))
    check(
        "1 isolation transmissibility at 83 Hz on 12 Hz balls",
        near(T, r["iso_transmissibility"], 0.0005),
        f"{T:.4f}",
    )


def optics():
    check("2 thermal IFOV 0.923 mrad", near(P.ifov() * 1e3, 0.923, 0.001), f"{P.ifov() * 1e3:.4f}")
    check("2 thermal GSD at 25 m is 2.31 cm", near(P.gsd(25) * 100, 2.31, 0.005))
    fov = math.degrees(P.fov(P.TH_W))
    check(
        "2 thermal FOV from 12 um agrees with SIYI's 31.9 deg within 1.5 deg",
        near(fov, 31.9, 1.5),
        f"{fov:.1f}",
    )
    check(
        "2 visible focal length 2,114 px from 84.5 deg",
        near(P.VIS_FPX, 2114, 1),
        f"{P.VIS_FPX:.1f}",
    )
    check("2 IEC 3 cm/px allows at most 32.5 m", near(P.max_height_for_gsd(0.03), 32.5, 0.05))
    hfd = P.TH_F**2 / (P.TH_FNUM * 2 * P.TH_PITCH)
    check(
        "2 hyperfocal distance of the thermal lens about 7 m", near(hfd, 7.04, 0.05), f"{hfd:.2f}"
    )


def survey():
    s = j("survey.json")
    pl = s["plan"]
    check(
        "3 trigger distance = 20 % of the 25.5 m footprint",
        near(pl["trigg_m"], 0.2 * pl["along_m"], 1e-3),
    )
    check(
        "3 13 lines 12.5 m apart cover 150 m",
        pl["n_lines"] == 13 and near(pl["spacing_m"], 12.5, 1e-6),
    )
    check("3 Chapter 34's mission check passes the plan", pl["verdict"] == "PASS")
    a, b = s["always"], s["lines"]
    check(
        "3 both SITL flights uploaded and finished",
        a["upload"] and a["reached"] and b["upload"] and b["reached"],
    )
    check(
        "3 switching the trigger per line wastes fewer photos",
        b["wasted"] < a["wasted"],
        f"{b['wasted']} < {a['wasted']}",
    )
    exc = a["spacing_mean"] - pl["trigg_m"]
    check(
        "3 photos come late by less than one 50 Hz step (10 cm at 5 m/s)",
        0 < exc < 0.10,
        f"{exc * 1000:.0f} mm",
    )
    check(
        "3 every point seen by at least 9 photos with the gimbal",
        b["gimbal"]["min"] >= 9,
        f"{b['gimbal']['min']}",
    )
    check(
        "3 a fixed camera loses overlap but keeps it above 5",
        b["fixed"]["min"] < b["gimbal"]["min"] and b["fixed"]["min"] >= 5,
    )
    check(
        "3 untreated geotag error = v x mean lag (0.40 m)",
        near(a["geotag"]["err_mean_m"], 0.40, 0.05),
        f"{a['geotag']['err_mean_m']}",
    )
    sd = 5 * 0.080 / math.sqrt(12)
    check(
        "3 after the mean lag, the error is v x spread (0.115 m)",
        near(a["geotag"]["err_after_mean_lag_m_rms"], sd, 0.02),
        f"{a['geotag']['err_after_mean_lag_m_rms']}",
    )


def video():
    v = j("survey.json")["video"]
    check(
        "4 raw 960 x 540 grey at 30 frames/s is 124.4 Mbit/s",
        near(960 * 540 * 8 * 30 / 1e6, v["raw_mbps"], 0.1),
    )
    run = {(r["codec"], r["kbps"]): r for r in v["runs"]}
    better = all(
        run[("libx265", k)]["psnr_db"] > run[("libx264", k)]["psnr_db"]
        for k in (500, 1000, 2000, 4000, 8000)
    )
    check("4 H.265 beats H.264 at every bit rate", better)
    mono = all(
        run[("libx264", a)]["psnr_db"] < run[("libx264", b)]["psnr_db"]
        for a, b in ((500, 1000), (1000, 2000), (2000, 4000), (4000, 8000))
    )
    check("4 quality rises with bit rate", mono)
    check(
        "4 H.265 at 1 Mbit/s is within 1 dB of H.264 at 2 Mbit/s",
        near(run[("libx265", 1000)]["psnr_db"], run[("libx264", 2000)]["psnr_db"], 1.0),
    )
    ir, k = run[("libx264-refresh", 2000)], run[("libx264", 2000)]
    check(
        "4 intra refresh cuts the largest frame to under a third",
        ir["max_frame_kB"] < k["max_frame_kB"] / 3,
        f"{ir['max_frame_kB']} vs {k['max_frame_kB']} kB",
    )
    ms = k["max_frame_kB"] * 8e3 / P.LINK_BPS * 1e3
    check(
        "4 the I-frame's time on a 9 Mbit/s link",
        near(ms, k["max_frame_ms_on_link"], 0.5),
        f"{ms:.0f} ms",
    )


def gimbal():
    g = j("gimbal.json")
    for ax in ("roll", "pitch"):
        r = g[ax]
        check(
            f"5 {ax}: brushless < servo < fixed",
            r["brushless"]["rms_deg"] < r["servo"]["rms_deg"] < r["fixed"]["rms_deg"],
        )
    check(
        "5 fixed camera's mean roll is RD-2's lean into the wind",
        near(g["roll"]["fixed"]["mean_deg"], g["flight"]["roll_mean"], 0.2),
    )
    check("5 brushless gimbal within SIYI's +-0.01 deg", g["pitch"]["brushless"]["max_deg"] < 0.01)
    check(
        "5 servo smears thermal 10x more than the brushless gimbal",
        g["pitch"]["servo"]["blur_th_px"] > 10 * g["pitch"]["brushless"]["blur_th_px"],
    )
    check(
        "5 imbalance m g d = 3.5 mN m",
        near(0.12 * 9.81 * 0.003 * 1e3, g["imbalance_static_mNm"], 0.05),
    )
    check(
        "5 imbalance triples the torque, not the error",
        g["pitch"]["unbalanced"]["torque_rms_mNm"] > 3 * g["pitch"]["brushless"]["torque_rms_mNm"]
        and near(g["pitch"]["unbalanced"]["rms_deg"], g["pitch"]["brushless"]["rms_deg"], 0.0005),
    )


def thermal():
    t = j("thermal.json")
    a = t["part_a"]
    check(
        "6 about 38 % of a 30 C blackbody's radiance lies in 8-14 um",
        near(a["band_fraction_30C"], 0.38, 0.01),
    )
    check("6 band radiance grows about 1.5 % per kelvin at 30 C", near(a["pct_per_K"], 1.5, 0.05))
    check(
        "6 emissivity left at 1 reads the glass low", a["apparent"]["eps1"] < a["true_module"] - 5
    )
    check(
        "6 the right settings recover the true temperature",
        near(a["apparent"]["right"], a["true_module"], 0.05),
    )
    rows = {r["h"]: r for r in t["part_b"]}
    check("6 the hot cell reads within 1 K at 10 m", near(rows[10.0]["cell_3x3_dT"], 15.0, 1.0))
    pts = [r["point_3x3_dT"] for r in t["part_b"]]
    check("6 the small hot point fades with height", all(x > y for x, y in zip(pts, pts[1:])))
    sm = {r["v"]: r for r in t["part_c"]}
    check(
        "6 smear = v tau / GSD (2.17 px at 5 m/s)",
        near(sm[5.0]["smear_px"], 5 * P.TH_TAU / P.gsd(25), 0.01),
    )
    check("6 the hot cell loses under 2 % at 2 m/s", sm[2.0]["cell_3x3_dT"] >= 0.98 * 15 - 0.1)
    pl = {p["v"]: p for p in t["part_d"]["plans"]}
    mins = 2e4 / (pl[2.0]["spacing_m"] * 2.0) * 1.15 / 60
    check("6 1 MW at 2 m/s takes 18.5 min", near(mins, pl[2.0]["minutes"], 0.1), f"{mins:.1f}")
    check(
        "6 ZT6's photo camera has 25x the IR pixels (IEC: about 30x)",
        near(P.VIS_W * P.VIS_H / (P.TH_W * P.TH_H), 25.3, 0.1),
    )


def ndvi():
    n = j("ndvi.json")
    m = n["2025-03-02"]
    check(
        "7 with the catalogue's -0.1 offset most blue pixels would be negative",
        m["negative_pct"]["blue"]["with_offset"] > 90
        and m["negative_pct"]["blue"]["as_stored"] == 0,
    )
    check(
        "7 the NDVI medians lie inside -1..1",
        all(-1 <= n[d]["median"] <= 1 for d in ("2025-03-02", "2025-05-21")),
    )
    check(
        "7 with the offset, most NDVI values would exceed 1",
        m["with_offset"]["outside_pm1_pct"] > 50,
    )
    areas = [m["dense_ha"] + m["sparse_ha"] + m["bare_ha"], n["change"]["area_ha"]]
    check("7 classes add up to the 1,600 ha window", all(near(x, 1600, 1) for x in areas))
    mx = n["mixed"]
    check("7 mixed pixels grow with pixel size", mx["10 m"] < mx["20 m"] < mx["60 m"])
    c = n["calibration"]
    check("7 a uniform cut in light leaves NDVI unchanged", c["same_cut_30"] == 0.0)
    nd = (0.42 - 0.06) / (0.42 + 0.06)
    check("7 haze lowers a crop's NDVI by 0.028", near(c["haze_added"], nd - 0.7778, 0.001))


def spray():
    s = j("spray.json")
    check(
        "8 25 L/ha at 5 m/s and 4 m needs 3.0 L/min", near(s["setup"]["q_target_lmin"], 3.0, 0.01)
    )
    check("8 166.7 Q / (v w) gives the target back", near(166.667 * 3.0 / 20, 25.0, 0.01))
    check(
        "8 all four SITL flights finished",
        all(
            s[c]["upload"] and s[c]["reached"] for c in ("constant", "scaled", "per_line", "runout")
        ),
    )
    check(
        "8 a constant pump at least doubles the CV",
        s["constant"]["cv_pct"] > 2 * s["scaled"]["cv_pct"],
    )
    check(
        "8 the scaled pump's mean dose within 5 % of 25 L/ha",
        near(s["scaled"]["mean_lha"], 25.0, 1.25),
    )
    check(
        "8 switching off in the turns sprays least outside",
        s["per_line"]["litres_outside"]
        < min(s[c]["litres_outside"] for c in ("constant", "scaled", "runout")),
    )
    check(
        "8 a run-out gives the most even dose",
        s["runout"]["pct_within_20"]
        >= max(s[c]["pct_within_20"] for c in ("constant", "scaled", "per_line")),
    )
    check(
        "8 the pump updates about three times a second",
        near(s["scaled"]["pump_update_s"], 1 / 3, 0.05),
    )
    d = s["drop"]
    check(
        "8 drag makes the fall longer than sqrt(2h/g) = 2.47 s",
        d["free"]["time_s"] > math.sqrt(2 * 30 / G0),
    )
    check("8 the parachute lands the box under 20 J", d["chute"]["energy_J"] < 20)


def integrate():
    r = j("integrate.json")
    p1, p2, p3, p4 = r["part1"], r["part2"], r["part3"], r["part4"]
    check(
        "9 1,982.6 - 300 + 197 + legs + cables = ZT6 mass",
        near(1982.6 - 300 + 197 + p1["legs_g"] + 15, p1["zt6"]["mass_g"], 0.2),
    )
    check("9 the ZT6 lengthens the flight", p1["zt6"]["t20_new_min"] > p1["old"]["t20_new_min"])
    check("9 ZT6 + Mid-360 breaks R1's 2 kg", p1["zt6_mid360"]["r1_margin_g"] < 0)
    check(
        "9 battery moves 103 x 108 / 641 mm forward",
        near(p2["battery_forward_mm"], 103 * 108 / 641, 0.1),
    )
    check(
        "9 Chapter 10's 31 deg and 75 mm reproduced",
        near(p3["tip_old_deg"], 31.0, 0.1) and near(p3["clear_old_mm"], 75, 1),
    )
    leg = {x["legs_mm"]: x for x in p3["legs"]}
    check(
        "9 220 mm legs restore 60 mm of clearance but tip at 26 deg",
        leg[220.0]["camera_clear_mm"] >= 60 and near(leg[220.0]["tip_deg"], 26.1, 0.1),
    )
    tip = math.degrees(math.atan2(p3["edge_needed_mm"], leg[220.0]["cg_height_mm"]))
    check("9 feet at the needed distance give 30 deg", near(tip, 30.0, 0.05), f"{tip:.2f}")
    check(
        "9 props enter above the ZT6's +25 deg limit",
        p4["props_enter_new_deg"] > p4["zt6_pitch_max"],
    )
    b = 1e-7 * 2 * 0.05 / r["part6"]["distance_m"] ** 3 * 1e6
    check("9 dipole field mu0/4pi x 2m/r^3", near(b, r["part6"]["b_max_uT"], 0.005), f"{b:.3f} uT")


def sources():
    txt = " ".join((SRC / "web-facts.md").read_text().split())  # quotes may wrap
    for q in (
        "10 times larger than the specified",
        "1.3 mm",
        "Both indicators of error were discounted",
        "Reliance on a single test method",
        "NETD ≤ 0,1 K at 30 °C",
        "max. 3 cm of the module edge per pixel",
        "3 x 3 pixel",
        "at least 9 Mpix",
        "15 Mbps (H.265 Codec)",
        "Angular Vibration Range ±0.01°",
        "200,000 points/s",
        "Rs 1,261 crore",
        "boa_offset_applied",
        "SPRAY_PUMP_RATE",
        "Windspeed < 28 km/h",
    ):
        check(f"10 source notes contain: {q}", q in txt)


def main():
    for f in (sensor, optics, survey, video, gimbal, thermal, ndvi, spray, integrate, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
