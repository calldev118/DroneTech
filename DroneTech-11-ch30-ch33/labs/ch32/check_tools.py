"""Section 32.10: check the chapter's numbers against the sources and against each other.

    tools/sitl/venv/bin/python labs/ch32/check_tools.py      # a few seconds (labs run once)

 1  RD-2's camera: focal length in pixels and fields of view from the IMX296's pixel
    (Raspberry Pi's table) and the lens, by hand against camera.py
 2  calibration: the real camera's result, and the three RD-2 view sets (Lab 32.1)
 3  features: ORB against SIFT; the village at every height; the sand failing, once with
    a confident wrong answer; RANSAC's number of tries (Lab 32.2)
 4  visual odometry: the four cases, the 40 ms offset found again, the 5 % height error
    against the net displacement, the sine-wave estimate of the speed error, tracking
    over the repeating sand, and the faint sand that fails silently (Lab 32.3)
 5  markers: the 20-pixel rule, the largest marker for the last metre, angle against
    range (Lab 32.4)
 6  precision landing: GNSS alone misses by the offset; vision within 5 cm; a wrong
    PLND_LAG wanders on the way down (Lab 32.5)
 7  stereo: errors against Chapter 18's Z^2 rule, the nearest depth (Lab 32.6)
 8  the quotations and parameter facts used in the text are in the saved sources
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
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
    AP, PX, WEB = "ardupilot-4.7.3.txt", "px4-1.18.0.txt", "web-facts.md"
    sys.path.insert(0, str(HERE))
    import camera as CAM

    # 1  the camera
    f = 3.2e-3 / (2 * 3.45e-6)
    check("1 f = 3.2 mm / 6.9 um = 463.8 px, as camera.py", abs(f - CAM.F) < 0.01,
          f"{f:.2f}")
    hf = math.degrees(2 * math.atan(728 / 2 / f))
    vf = math.degrees(2 * math.atan(544 / 2 / f))
    check("1 fields of view 76.3 x 60.8 deg", abs(hf - 76.25) < 0.05 and abs(vf - 60.78) < 0.05,
          f"{hf:.2f} x {vf:.2f}")
    check("1 the sensor facts are Raspberry Pi's", has(WEB, "Sony IMX296", "3.45 µm × 3.45 µm",
                                                       "1456 × 1088 pixels",
                                                       "Uses a global shutter mechanism."))

    # 2  calibration
    c = j("calib.json")
    r = c["real"]
    check("2 OpenCV's 13 photos: all used, RMS under 0.2 px", r["used"] == 13 and r["rms_px"] < 0.2,
          f"{r['rms_px']} px, fx {r['fx']}")
    g, fr, ce = (c["rd2"][k] for k in ("good", "frontal", "centre"))
    check("2 good views: focal length within 0.1 %, edge error about 1 px",
          abs(g["fx_err_pct"]) < 0.1 and g["model_err_edge_px"] < 1.5,
          f"{g['fx_err_pct']} %, {g['model_err_edge_px']} px")
    check("2 all three sets have RMS of 0.1 px or so (RMS alone cannot tell them apart)",
          max(x["rms_px"] for x in (g, fr, ce)) < 0.13)
    check("2 square-on views: focal length 9.7 % low, error everywhere",
          fr["fx_err_pct"] < -9 and fr["model_err_mean_px"] > 15)
    check("2 centre-only views: right focal length, 40 px wrong near the edges",
          abs(ce["fx_err_pct"]) < 0.2 and ce["model_err_edge_px"] > 30)
    check("2 ignoring the distortion: up to 276 px", c["rd2"]["no_distortion_model"]["err_max_px"] > 270)

    # 3  features
    ft = j("features.json")
    o, s = ft["compare"]["ORB"], ft["compare"]["SIFT"]
    # the book's run: 8 times; the ratio depends on the processor and how busy it is
    check("3 ORB several times faster than SIFT, both map within 0.5 px",
          s["det_ms"] / o["det_ms"] > 3 and o["map_err_px"] < 0.5 and s["map_err_px"] < 0.5,
          f"{o['det_ms']} vs {s['det_ms']} ms, {s['det_ms'] / o['det_ms']:.1f} times")
    v = ft["sweep"]["village"]
    check("3 the village matches from 20, 40 and 80 m", all(x["ok"] for x in v))
    sd = {x["height_m"]: x for x in ft["sweep"]["sand"]}
    check("3 the sand works from 2 and 5 m and fails from 10 m up",
          sd[2]["ok"] and sd[5]["ok"] and not any(sd[h]["ok"] for h in (10, 20, 40)))
    check("3 from 20 m RANSAC 'agrees' on a wrong answer (33 inliers, 1 correct)",
          sd[20]["inliers"] >= 30 and sd[20]["correct_matches"] <= 2
          and sd[20]["map_err_px"] > 100)
    n50 = math.log(0.01) / math.log(1 - 0.5 ** 4)
    n11 = math.log(0.01) / math.log(1 - (sd[5]["inlier_pct"] / 100) ** 4)
    check("3 RANSAC tries for 99 %: 72 at half inliers, about 27,000 at 11.4 %",
          math.ceil(n50) == 72 and 25000 < n11 < 29000, f"{n50:.1f}, {n11:.0f}")

    # 4  visual odometry
    vo = j("vo.json")
    check("4 attitude used: 0.15 m/s RMS, drift 0.14 % of 318 m",
          vo["right"]["v_err_rms"] < 0.2 and vo["right"]["drift_pct"] < 0.2)
    check("4 camera taken as level: speed useless (10 m/s RMS), position under 1 %",
          vo["level"]["v_err_rms"] > 5 and vo["level"]["drift_pct"] < 1,
          f"{vo['level']['v_err_rms']} m/s, {vo['level']['drift_pct']} %")
    check("4 track agreement: 99.7 % with the attitude, about half without or late",
          vo["right"]["agree_pct"] > 99 and vo["level"]["agree_pct"] < 60
          and vo["late40"]["agree_pct"] < 70)
    check("4 attitude 40 ms late: speed jitter 40 times larger, yet small drift",
          vo["late40"]["jitter"] / vo["right"]["jitter"] > 30 and vo["late40"]["drift_m"] < 1)
    check("4 the offset is found again from the data: 40 ms",
          abs(vo["offset_search"]["found_correction_s"] - 0.040) < 0.0026)
    check("4 height 5 % high: drift = 5 % of the 50 m net displacement",
          abs(vo["height5"]["drift_m"] - 0.05 * 50) < 0.3, f"{vo['height5']['drift_m']} m")
    amp = 30 * math.tan(math.radians(2 * math.pi * 2 * 2 * 0.040)) * 2 * math.pi * 2
    check("4 sine wobble 2 deg at 2 Hz, 40 ms late, 30 m: about 6.6 m/s",
          abs(amp - 6.6) < 0.2, f"{amp:.2f}")
    check("4 the repeating sand is tracked from 10, 25 and 40 m (speed < 0.2 m/s RMS)",
          all(vo[f"sand{h}"]["v_err_rms"] < 0.2 for h in (10, 25, 40)))
    fa = {r["contrast"]: r for r in vo["faint"]}
    check("4 faint sand: works at 0.3 of the contrast, fails at 0.1 with > 100 tracks",
          fa[0.3]["v_err_rms"] < 0.1 and fa[0.1]["drift_pct"] > 50
          and fa[0.1]["tracks_median"] > 100, f"{fa[0.1]['drift_pct']} %")
    check("4 track agreement exposes the faint sand: 99.0 % at 0.3, under 60 % at 0.1",
          fa[0.3]["agree_pct"] > 95 and fa[0.1]["agree_pct"] < 60 and fa[0.03]["agree_pct"] < 20)
    noise = math.sqrt(20) * 2
    snr = {c: math.sqrt(max(fa[c]["laplacian_std"] ** 2 - noise ** 2, 0)) / noise
           for c in (1.0, 0.3, 0.1)}
    check("4 Laplacian noise floor 8.9; texture/noise about 2.0, 0.6, 0.3",
          abs(noise - 8.94) < 0.01 and abs(snr[1.0] - 2.0) < 0.15
          and abs(snr[0.3] - 0.6) < 0.1 and abs(snr[0.1] - 0.3) < 0.1,
          ", ".join(f"{c}: {v:.2f}" for c, v in snr.items()))

    # 5  markers
    mk = j("markers.json")
    px = [mk[k]["side_px_at_max"] for k in ("0.30", "0.50", "0.75")]
    check("5 highest reliable height: 6, 10 and 20 m; marker then 17 to 23 px",
          [mk[k]["max_h_90"] for k in ("0.30", "0.50", "0.75")] == [6, 10, 20]
          and all(15 < x < 25 for x in px), f"{px}")
    fit = 2 * 0.75 * math.tan(math.radians(CAM.VFOV / 2))
    check("5 the image is 0.88 m tall at PLND_ALT_MIN's 0.75 m", abs(fit - 0.88) < 0.005)
    cen = {x["height_m"]: x["detect_pct"] for x in mk["0.50"]["centred"]}
    check("5 0.50 m marker over the pad: 82.5 % at 0.75 m, 97.5 % at 1.0 m",
          cen[0.75] < 90 and cen[1.0] > 95)
    r10 = next(x for x in mk["0.50"]["rows"] if x["height_m"] == 10)
    side = 10 * math.tan(math.radians(r10["angle_err_deg"])) * 100
    check("5 at 10 m the angle is worth 2 mm sideways, the range 19 cm",
          side < 0.5 and r10["range_err_cm"] > 10, f"{side:.2f} cm vs {r10['range_err_cm']} cm")

    # 6  precision landing
    pl = j("precland.json")
    check("6 GNSS alone lands where it believes home is: 1.87 m from the pad",
          abs(pl["gps"]["miss_m"] - pl["pad"]["offset_m"]) < 0.05)
    check("6 every vision landing within 7 cm",
          all(pl[k]["miss_m"] < 0.07 for k in ("vision", "vision_wind", "slow_lag_default",
                                               "slow_lag_set")))
    b0 = pl["slow_lag_default"]["bands"]["6-10 m"]["mean_cm"]
    b1 = pl["slow_lag_set"]["bands"]["6-10 m"]["mean_cm"]
    check("6 slow camera, PLND_LAG wrong: 3 times the mean wander at 10 to 6 m", b0 > 3 * b1,
          f"{b0} vs {b1} cm")

    # 7  stereo
    st = j("stereo.json")
    check("7 f B = 34.8 px m; nearest depth with 64 disparities 0.55 m",
          abs(st["fB"] - 34.78) < 0.01 and abs(st["min_depth_m"] - 0.55) < 0.01)
    near = [x for x in st["surfaces"].values() if x["Z"] <= 12]
    check("7 up to 12 m the error follows Z^2 dd / (f B) within 20 %",
          all(abs(x["rms_err_m"] / x["predicted_m"] - 1) < 0.2 for x in near),
          ", ".join(f"{x['Z']:.0f} m {x['rms_err_m']:.2f}/{x['predicted_m']:.2f}" for x in near))
    check("7 disparity errors 0.1 to 0.3 px up to 12 m",
          all(0.09 < x["disp_rms_px"] < 0.3 for x in near))

    # 8  sources
    check("8 Ingenuity's last flight, in NASA's words",
          has(WEB, "relatively featureless sand ripples",
              "the navigation system couldn't find enough surface features to track",
              "Lack of surface texture gave the navigation system too little information to work with.",
              "well-textured (pebbly) but flat terrain", "Jan. 18, 2024",
              "Completed 128.8 flying minutes, covering 10.5 miles (17.0 kilometers)"))
    check("8 how Ingenuity navigated, in its chief pilot's words",
          has(WEB, "the downward-looking navcams takes 30 pictures a second",
              "the difference between the predicted and actual locations of these features"))
    check("8 OAK-D Lite: 75 mm, ideal range ~80 cm - 12 m",
          has(WEB, "baseline of 7.5 cm (75 mm)", "Ideal range: ~80cm - 12m"))
    check("8 ArduPilot: PLND_LAG and the history it sets; the MAVLink angles",
          has(AP, '"LAG", 9, AC_PrecLand, _lag_s, 0.02f', "inertial_buffer_size",
              "Vector3f{-tanf(packet.angle_y), tanf(packet.angle_x), 1.0f}",
              "packet.frame != MAV_FRAME_BODY_FRD && packet.frame != MAV_FRAME_LOCAL_FRD"))
    check("8 ArduPilot: ALT_MIN 0.75 m, ALT_MAX 8 m, XY_DIST_MAX 2.5 m, the defaults",
          has(AP, "_sensor_min_alt_m, 0.75", "_sensor_max_alt_m, 8",
              "_xy_max_dist_desc_m, 2.5f"))
    check("8 ArduPilot: external navigation sources and VISO_TYPE",
          has(AP, "6:ExternalNav", "0:None,1:MAVLink,2:IntelT265,3:VOXL(ModalAI)"))
    check("8 PX4: LANDING_TARGET angles become an IR-LOCK report; PLD_HACC_RAD 0.2 m",
          has(PX, "irlock_report.pos_x = landing_target.angle_x", "PLD_HACC_RAD",
              "default: 0.2", "EKF2_EV_CTRL"))

    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
