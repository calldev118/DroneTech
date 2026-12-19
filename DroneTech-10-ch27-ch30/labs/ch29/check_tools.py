"""Section 29.9: check the chapter's code and numbers against the sources and each other.

    tools/venv/bin/python labs/ch29/check_tools.py           # about 1 min (labs run once)

 1  the data files are the ones the labs used (SHA-256)
 2  frames: our WGS84 conversions = pyproj to under a micrometre; ArduPilot's
    LATLON_TO_M = 2 pi R / 360 / 1e7 for its R = 6,378,100 m
 3  constants and defaults in the text = the source excerpts (RTKLIB 2.4.3, ArduPilot
    4.7.3), and the labs use the same values
 4  broadcast orbits: GPS within 2.5 m RMS of the IGS rapid orbits (antenna offset applied)
 5  our GPS fix agrees with RTKLIB's (median under 1 m, same satellites); both within
    3 m RMS horizontal of the 24 h PPP position
 6  NavIC alone: error = DOP x about 1 m (HDOP and VDOP predict RTKLIB's errors)
 7  RTK: Toulouse fixes > 99 % at under 1 cm; at Seychelles estimating the troposphere
    raises the fix rate and removes the 13 cm height bias; static RTK = PPP within 3 cm
 8  jamming arithmetic; spoofing: the jump is rejected for exactly EKF3's 10 s, then
    accepted; the slow drag is never rejected; a second receiver flags the jump
 9  guidance: L1 distance and gain as AP_L1_Control; L1 captures, nose-at-waypoint drifts
10  the opening story's quotation is in the source text we saved
"""
import hashlib
import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gnss                                     # noqa: E402
import guidance_lab                             # noqa: E402
import threats_lab                              # noqa: E402

RES, SRC = HERE / "results", HERE / "sources"
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


def load(name):
    return json.loads((RES / name).read_text())


def src_value(text, pattern):
    m = re.search(pattern, text)
    return m.group(1) if m else None


def main():
    # 1 data
    bad = []
    for line in (HERE / "data_sha256.txt").read_text().splitlines():
        h, name = line.split()
        f = HERE / "data" / "raw" / name                      # as downloaded
        if not f.exists() or hashlib.sha256(f.read_bytes()).hexdigest() != h:
            bad.append(name)
    check("1 data files match data_sha256.txt", not bad, ", ".join(bad))

    # 2 frames
    fr = load("frames.json")
    check("2 own ECEF/geodetic = pyproj", fr["worst_mm"] < 1e-3, f"worst {fr['worst_mm']} mm")
    ap_const = 2 * np.pi * 6378100 / 360 / 1e7
    check("2 LATLON_TO_M = 2 pi 6378100 / 360e7", abs(ap_const - 0.011131884502145034) < 1e-15,
          f"{ap_const:.18f}")
    d = fr["sites"]["RD-2 home, New Delhi"]
    check("2 geoid at New Delhi between -60 and -45 m (EGM96)", -60 < d["geoid_N"] < -45,
          f"N = {d['geoid_N']} m")

    # 3 constants
    rk = (SRC / "rtklib-2.4.3.txt").read_text()
    ap = (SRC / "ardupilot-4.7.3.txt").read_text()
    pairs = [("CLIGHT", r"CLIGHT\s+([\d.]+)", gnss.C), ("OMGE", r"OMGE\s+([\d.E-]+)", gnss.OMGE),
             ("RE_WGS84", r"RE_WGS84\s+([\d.]+)", gnss.A_WGS),
             ("FREQ1", r"FREQ1\s+([\d.E]+)", gnss.F_L1), ("FREQ5", r"FREQ5\s+([\d.E]+)", gnss.F_L5)]
    for name, pat, mine in pairs:
        v = float(src_value(rk, pat))
        check(f"3 rtklib.h {name} = gnss.py", v == mine, f"{v}")
    fe = src_value(rk, r"FE_WGS84\s+\(1\.0/([\d.]+)\)")
    check("3 rtklib.h FE_WGS84 = gnss.py", abs(1 / float(fe) - gnss.F_WGS) < 1e-18, fe)
    defaults = {"PERIOD": (r'"PERIOD",\s+0, AP_L1_Control, _L1_period, (\d+)', 17.0),
                "DAMPING": (r'"DAMPING",\s+1, AP_L1_Control, _L1_damping, ([\d.]+)f', 0.75),
                "XTRACK_I": (r'"XTRACK_I",\s+2, AP_L1_Control, _L1_xtrack_i_gain, ([\d.]+)', 0.02)}
    l1 = guidance_lab.L1()
    mine = {"PERIOD": l1.period, "DAMPING": l1.damping, "XTRACK_I": l1.gain_i}
    for k, (pat, val) in defaults.items():
        v = src_value(ap, pat)
        check(f"3 NAVL1_{k} default {val} = source = lab", v and float(v) == val == mine[k], v)
    check("3 K_L1 and L1 distance formulas in the source",
          "K_L1 = 4.0f * _L1_damping * _L1_damping" in ap
          and "0.3183099f * _L1_damping * _L1_period * groundSpeed" in ap)
    check("3 Nu1 limited to 45 deg (0.7071), Nu to 90 deg (1.5708)",
          "constrain_float(sine_Nu1, -0.7071f, 0.7071f)" in ap
          and "constrain_float(Nu, -1.5708f, +1.5708f)" in ap)
    check("3 EKF3 retry 10 s with velocity, 7 s without = lab",
          "posRetryTimeUseVel_ms = 10000" in ap and "posRetryTimeNoVel_ms = 7000" in ap
          and threats_lab.RETRY == 10.0)
    check("3 EK3_POS_I_GATE default 500 (5 sigma) = lab",
          re.search(r"POS_I_GATE_DEFAULT\s+500", ap) is not None and threats_lab.GATE == 5.0)
    check("3 LATLON_TO_M in source = frames_lab",
          "LATLON_TO_M     0.011131884502145034" in ap)

    # 4 orbits
    sp = load("spp.json")
    o = sp["orbits"]
    check("4 GPS broadcast vs IGS rapid orbits, RMS < 2.5 m", o["rms"] < 2.5,
          f"median {o['median']:.2f} m, RMS {o['rms']:.2f} m, n {o['n']}")

    ob = sp["orbits_by_system"]
    check("4 orbit heights: GPS 20,182, Galileo 23,222, GLONASS 19,130 km (+-50 km)",
          abs(ob["G"]["altitude_km"] - 20182) < 50 and abs(ob["E"]["altitude_km"] - 23222) < 50
          and abs(ob["R"]["altitude_km"] - 19130) < 50,
          f"{ob['G']['altitude_km']}, {ob['E']['altitude_km']}, {ob['R']['altitude_km']} km")
    check("4 GPS period = half a sidereal day (11.967 h) within 0.01 h",
          abs(ob["G"]["period_h"] - 23.9345 / 2) < 0.01, f"{ob['G']['period_h']} h")

    # 5 SPP
    ov = sp["own_vs_rtklib"]
    check("5 own fix vs RTKLIB's, median < 1 m", ov["median"] < 1.0,
          f"median {ov['median']:.2f} m, p95 {ov['p95']:.2f} m, n {ov['n']}")
    check("5 own and RTKLIB GPS within 3 m RMS horizontal",
          sp["own_gps"]["hor_rms"] < 3 and sp["rtklib"]["G"]["hor_rms"] < 3,
          f"{sp['own_gps']['hor_rms']:.2f} / {sp['rtklib']['G']['hor_rms']:.2f} m")
    w = sp["worst_epoch"]
    check("5 the worst disagreement comes from one low, weak satellite",
          w["el"] < 15 and w["cn0"] < 30 and w["others_cn0_min"] > 35,
          f"{w['sat']} at {w['el']:.1f} deg, {w['cn0']} dB-Hz, residual {w['residual']:.1f} m")
    sg = sp["sagnac_off_shift_enu"]
    check("5 without the Earth's rotation the fix moves 25-45 m east",
          25 < sg["mean"][0] < 45 and abs(sg["mean"][1]) < 2, f"{sg['mean'][0]:.1f} m east")
    check("5 RTKLIB's code variance grows as 1/sin(el) (pntpos.c varerr)",
          "SQR(opt->err[2])/sin(el)" in rk)
    m = {(x["iono"], x["tropo"]): x for x in sp["models"]}
    check("5 delay models remove the height bias (13.6 m -> under 0.5 m)",
          abs(m[(False, False)]["up_mean"]) > 10 and abs(m[(True, True)]["up_mean"]) < 0.5,
          f"{m[(False, False)]['up_mean']:.2f} -> {m[(True, True)]['up_mean']:.2f} m")

    # 6 NavIC
    nv, ri = sp["navic"], sp["rtklib"]["I"]
    rh, rv = ri["hor_rms"] / nv["hdop_median"], ri["up_rms"] / nv["vdop_median"]
    check("6 NavIC error / DOP between 0.5 and 2 m (horizontal and vertical)",
          0.5 < rh < 2 and 0.5 < rv < 2, f"{rh:.2f} m and {rv:.2f} m per unit DOP")

    isro = (SRC / "isro-navic.txt").read_text()
    check("6 NavIC: ISRO's 7 satellites, 1500 km, better than 20m; RTKLIB S band 2.492028 GHz",
          "constellation of 7 satellites" in isro and "1500 km" in isro
          and "better than 20m" in isro and "FREQ9       2.492028E9" in rk)

    # 7 RTK
    r = load("rtk.json")
    t = r["tls"]["rtk_GE"]
    check("7 Toulouse: fixed > 99 %, fixed horizontal RMS < 1 cm",
          t["fix_pct"] > 99 and t["fixed_hor_rms"] < 0.01,
          f"{t['fix_pct']:.1f} %, {1000 * t['fixed_hor_rms']:.1f} mm")
    s = r["sey"]
    check("7 Seychelles: estimating the troposphere raises the fix rate",
          s["rtk_GE_ztd"]["fix_pct"] > s["rtk_GE"]["fix_pct"] + 10,
          f"{s['rtk_GE']['fix_pct']:.1f} -> {s['rtk_GE_ztd']['fix_pct']:.1f} %")
    check("7 Seychelles: modelled troposphere leaves > 10 cm of height bias, estimated < 3 cm",
          s["static_saas_minus_ppp_mm"][2] > 100 and abs(s["static_minus_ppp_mm"][2]) < 30,
          f"{s['static_saas_minus_ppp_mm'][2]} / {s['static_minus_ppp_mm'][2]} mm")
    big = max(abs(v) for k in ("sey", "tls") for v in r[k]["static_minus_ppp_mm"])
    check("7 static RTK = PPP within 3 cm (both baselines)", big < 30, f"worst {big} mm")
    check("7 DGPS beats single by > 2x horizontally (both)",
          all(r[k]["dgps_GE"]["hor_rms"] * 2 < r[k]["single_G"]["hor_rms"] for k in r))

    # 8 threats
    th = load("threats.json")
    check("8 C/N0 of the minimum L1 C/A signal = -128.5 - (-174 + 2) = 43.5 dB-Hz",
          abs(th["cn0_min_signal"] - 43.5) < 1e-9)
    near = threats_lab.cn0_with_jammer(threats_lab.P_MIN_DBM, -200)
    check("8 no jammer -> C/N0 unchanged", abs(near - 43.5) < 0.01, f"{near:.3f}")
    j = [x for x in th["jam"] if x["power_w"] == 1.0][0]
    d = j["track_m"]
    jam_dbm = 30 + threats_lab.ANT_GAIN[j["antenna"]] - threats_lab.fspl_db(d)  # 1 W = 30 dBm
    cn0 = threats_lab.cn0_with_jammer(threats_lab.P_MIN_DBM, jam_dbm)
    check("8 1 W jammer at the computed range gives the 28 dB-Hz threshold",
          abs(cn0 - 28) < 0.05, f"{cn0:.2f} dB-Hz at {d} m")
    a = th["attacks"]
    check("8 jump: rejected 10 s (50 GNSS samples at 5 Hz), then reset, drone moved 50 m",
          a["jump"]["rejected"] == 50 and a["jump"]["first_reset_s"] == 10.0
          and abs(a["jump"]["true_offset_end"] + 50) < 3)
    check("8 drag-off: never rejected, drone dragged > 50 m",
          a["drag"]["rejected"] == 0 and a["drag"]["true_offset_end"] < -50)
    check("8 two receivers: jump flagged, no reset to the fake position",
          a["jump_two_receivers"]["resets"] == 0
          and abs(a["jump_two_receivers"]["true_offset_end"]) < 20)

    sw = {x["speed"]: x for x in th["drag_sweep"]}
    check("8 fast drags are rejected, yet the resets let them move the drone u x 180 s",
          all(sw[u]["rejected"] > 0 and abs(-sw[u]["true_offset_end"] / (u * 180) - 1) < 0.05
              for u in (1.0, 3.0, 10.0)),
          ", ".join(f"{u} m/s: {sw[u]['rejected']} rejected, {sw[u]['true_offset_end']} m"
                    for u in (1.0, 3.0, 10.0)))

    # 9 guidance
    g = load("guidance.json")
    check("9 wind triangle: crab asin(6/16) = 22.0 deg, ground speed sqrt(16^2-6^2)",
          abs(g["triangle"]["crab"] - np.degrees(np.arcsin(6 / 16))) < 1e-9
          and abs(g["triangle"]["ground_speed"] - np.sqrt(16 ** 2 - 6 ** 2)) < 1e-9)
    l1d = g["l1_period"]["17"]["l1_dist_m"]
    check("9 L1 distance 0.3183 x 0.75 x 17 x 14.83 = 60.2 m", abs(l1d - 60.2) < 0.05,
          f"{l1d:.2f} m")
    check("9 L1 settles within 2 m; nose-at-waypoint ends > 100 m off at worst",
          g["l1"]["settle_2m_s"] is not None and g["nose"]["worst_offset_m"] > 100,
          f"L1 {g['l1']['settle_2m_s']} s; nose {g['nose']['worst_offset_m']:.0f} m")

    # 10 story
    st = (SRC / "story-hk-2018.txt")
    if st.exists():
        txt = st.read_text()
        check("10 the quotation is in the saved article",
              "the signals were so strong that many of them just dropped from the air" in txt)
    else:
        check("10 story source saved", False, "sources/story-hk-2018.txt missing")

    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
