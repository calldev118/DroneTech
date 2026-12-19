"""Section 37.9: check the chapter's numbers against the sources and against each other.

   tools/venv/bin/python labs/ch37/check_tools.py      # a second (labs run once)

1  the helicopter rotor: CCPM, flapping, vortex ring state, autorotation (Lab 37.1)
2  RD-3Q's sizing: hover, propellers, motors, booms, drag, endurance, layouts (Lab 37.2)
3  the transition: translational lift, back-transition, corridor (Lab 37.3)
4  ArduPlane SITL: mission plans, weathervaning, cant, cruise-motor failure (Lab 37.4)
5  coaxial, tricopter, redundancy and tether (Lab 37.5)
6  scaling, energy sources and solar power (Lab 37.6)
7  the quotations and facts from the web and the ArduPlane source used in the text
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


def vh(t, d):
    return math.sqrt(t / (2 * RHO * math.pi * d * d / 4))


def rotor():
    rot = j("rotor.json")
    c = rot["ccpm"]
    psi = [0.0, 120.0, -120.0]
    fwd = [8 + 2 * math.cos(math.radians(p)) for p in psi]
    rgt = [8 + 2 * math.sin(math.radians(p)) for p in psi]
    check("1 CCPM 2 deg forward = (10, 7, 7)", all(near(a, b, 0.01) for a, b in
                                                    zip(fwd, c["cyclic_fwd_2"])), fwd)
    check("1 CCPM 2 deg right = (8, 9.73, 6.27)", all(near(a, b, 0.01) for a, b in
                                                      zip(rgt, c["cyclic_right_2"])))
    check("1 CCPM inverse recovers (8, 2, -1)", c["inverse_check"] == [8.0, 2.0, -1.0])
    fl = rot["flapping"][0]
    check("1 teetering blade lags 90 deg", near(fl["lag_deg"], 90, 0.5), fl["lag_deg"])
    b0 = 8 * (math.radians(8) / 8 - 0.05 / 6)
    check("1 coning 4.18 deg (gamma 8, 8 deg, lambda 0.05)",
          near(math.degrees(b0), fl["coning_deg"], 0.01), f"{math.degrees(b0):.2f}")
    for row in rot["flapping"]:
        lag = math.degrees(math.atan2(row["gamma"] / 8, row["nu"] ** 2 - 1))
        check(f"1 lag theory gamma {row['gamma']:g} nu {row['nu']:g}: {lag:.1f} deg",
              near(lag, row["lag_deg"], 0.6), row["lag_deg"])
    ax = rot["axial"]
    check("1 Johnson: unstable about -0.5 to -1.5 vh", near(ax["unstable"][0], -1.5, 0.05)
          and near(ax["unstable"][1], -0.45, 0.06), ax["unstable"])
    check("1 ideal autorotation -1.9 vh", near(ax["ideal_autorotation"], -1.9, 0.05))
    L = rot["limits"]["RD-3Q lift rotors"]
    v = vh(4.146 * G0 / 4, 13 * 0.0254)
    check("1 RD-3Q vh 6.96 m/s", near(v, L["vh"], 0.01), f"{v:.3f}")
    check("1 RD-3Q rough from 0.23 vh = 1.60 m/s", near(0.23 * v, L["rough_from"], 0.01))
    check("1 RD-3Q 1.60 m/s = 315 ft/min", near(L["rough_from"] / 0.3048 * 60, 315, 1.0))
    check("1 RD-3Q unstable 3.48 to 10.44 m/s", near(0.5 * v, L["unstable"][0], 0.01)
          and near(1.5 * v, L["unstable"][1], 0.01))
    check("1 Q_WP_SPD_DN 1.5 is below RD-3Q's roughness", 1.5 < L["rough_from"])
    v22 = rot["limits"]["V-22 Osprey (VTOL)"]
    check("1 V-22 rough from 4.9 m/s (964 ft/min)", near(v22["rough_from"], 4.9, 0.05)
          and v22["fpm_rough"] == 964)
    p = rot["paper_rotor"]
    a = math.pi * p["radius_m"] ** 2
    w = p["mass_g"] / 1000 * G0
    v0 = math.sqrt(w / (2 * RHO * a))
    check("1 paper spinner vh 0.378 m/s", near(v0, p["vh"], 0.002), f"{v0:.3f}")
    check("1 paper spinner falls at 1.8 vh = 0.68 m/s", near(1.8 * v0, p["v_descent"], 0.01))
    cd = 2 * w / (RHO * a * p["v_descent"] ** 2)
    check("1 autorotating disc CD 1.23 (Johnson about 1.2)", near(cd, 1.23, 0.02), f"{cd:.3f}")
    o = rot["one_vs_four"]
    wq = 1.902 * G0
    pq = wq ** 1.5 / math.sqrt(2 * RHO * 4 * math.pi * 0.254 ** 2 / 4) / 0.69
    ph = wq ** 1.5 / math.sqrt(2 * RHO * math.pi * 0.8 ** 2 / 4) / 0.70 * 1.10
    check("1 quad 165.6 W, helicopter 114.0 W", near(pq, o["p_quad"], 0.3)
          and near(ph, o["p_heli"], 0.3), f"{pq:.1f} {ph:.1f}")
    check("1 ratio 0.69", near(o["ratio"], 0.69, 0.005))


def sizing():
    s = j("sizing.json")
    check("2 lift system 958 g", sum(g for _n, g in s["lift_parts"]) == s["lift_g"] == 958)
    check("2 RD-3Q = RD-3 v2 + lift = 4.146 kg", near(s["mass_v2"] + 0.958, s["mass"], 0.001))
    ar = s["arms"]
    check("2 motors 370 mm from the 76 mm CG", near(0.076 - ar["x_front"], 0.37, 0.001)
          and near(ar["x_rear"] - 0.076, 0.37, 0.001))
    f13 = [f for f in s["fit"] if f["d_in"] == 13][0]
    check("2 13-inch: arm 359 mm min, gaps 83 and 470 mm", f13["d_arm_min"] == 0.359
          and f13["inner_gap"] == 0.083 and f13["tip_gap"] == 0.47)
    pr = s["props"]
    best = min(pr, key=lambda k: pr[k]["p_shaft"])
    check("2 13 x 6.5 needs least shaft power (89.4 W)", best == "apce_13x65"
          and pr[best]["p_shaft"] == 89.4)
    h = s["lift"]["hover"]
    drawn = 4 * h["p_shaft"] / h["eff_chain"]
    check("2 hover: 452 W from the cells, 424 W into the ESCs", near(drawn, 452, 1.0)
          and near(h["p_elec"], 424, 0.5) and h["p_elec"] < drawn, f"{drawn:.1f}")
    check("2 hover 30.2 A pack, 10.1 A per cell", near(h["i_pack"] / 3, h["i_cell"], 0.05))
    kv = {r["kv"]: r for r in s["kv_scan"]}
    check("2 800 KV: T/W 2.35 / 2.02 / 1.82", (kv[800]["tw100"], kv[800]["tw50"],
                                               kv[800]["tw20"]) == (2.35, 2.02, 1.82))
    check("2 580 KV: T/W 1.27 at 20 %", kv[580]["tw20"] == 1.27)
    r = kv[880]["i_pack_full20"] / kv[800]["i_pack_full20"]
    check("2 880 KV draws 18 % more at full throttle", near(r, 1.18, 0.01), f"{r:.3f}")
    b = s["booms"]
    check("2 hover 84.3 Hz = 5,056 rpm / 60", near(5056 / 60, b["hover_1x"], 0.05))
    r1 = b["rows"][0]
    check("2 20 x 18 front mode inside the rotor band", b["band_1x"][0] < r1["front"] <
          b["band_1x"][1], r1["front"])
    r2 = b["rows"][1]
    check("2 22 x 20 sits closer to hover than 20 x 18",
          abs(r2["front"] - b["hover_1x"]) < abs(r1["front"] - b["hover_1x"]))
    check("2 delta CD0 0.0116 = 0.0058 m^2 / 0.5 m^2", near(sum(v for _n, v in
                                                               s["drag_items"]) / 0.5, s["dcd0"], 0.0002))
    q = 0.5 * RHO * 16 ** 2
    cl = 4.146 * G0 / (q * 0.5)
    cd = s["cd0_q"] + 0.0468 * cl ** 2
    p16 = q * 0.5 * cd * 16 / (0.73 * 0.85)
    c = s["cruise"]
    check("2 RD-3Q 103.4 W at 16 m/s", near(p16, c["RD-3Q"]["p16"], 0.2), f"{p16:.1f}")
    e = s["vtol_energy"]
    check("2 VTOL energy 9.4 + 7.1 = 16.5 Wh", near(e["wh"] + e["reserve_wh"], e["total_wh"],
                                                   0.05))
    t = (0.8 * 194.4 - e["total_wh"]) / c["RD-3Q"]["p16"] * 60
    check("2 endurance 80.7 min", near(t, c["RD-3Q"]["endurance16"], 0.2), f"{t:.1f}")
    check("2 mass costs 10.4 W, drag 23.4 W",
          near(c["v2 at RD-3Q mass"]["p16"] - c["RD-3 v2"]["p16"], 10.4, 0.05)
          and near(c["RD-3Q"]["p16"] - c["v2 at RD-3Q mass"]["p16"], 23.4, 0.05))
    vs = math.sqrt(2 * 4.146 * G0 / 0.5 / (RHO * 1.2))
    check("2 stall 10.49 m/s at CLmax 1.2", near(vs, c["RD-3Q"]["v_stall"], 0.05), f"{vs:.2f}")
    cf = s["configs"]
    check("2 tilt-rotor flies longest, multirotor shortest", max(cf, key=lambda k:
          cf[k]["endurance16"]) == "tilt-rotor (tri)" and min(cf, key=lambda k:
          cf[k]["endurance16"]) == "multirotor")
    wd = s["wind"]["cases"]["tailsitter, wing facing the wind"]
    lean = math.degrees(math.atan(23.5 / (4.146 * G0)))     # same weight as RD-3Q
    check("2 tailsitter leans 30 deg in 8 m/s", near(lean, wd["lean_deg"], 0.5), f"{lean:.1f}")
    check("2 thrust x 1.155 = 1 / cos 30", near(1 / math.cos(math.radians(30)),
                                                 wd["thrust_ratio"], 0.002))
    check("2 battery mark 86.1 mm", near(s["battery_x"], 0.086, 0.001))


def transition():
    t = j("transition.json")
    f = t["forward"]
    w = 4.146 * G0
    lift = 0.5 * RHO * 14 ** 2 * 0.5 * 0.41
    check("3 wing lifts 24.6 N at 14 m/s (CL 0.41)", near(lift, 24.6, 0.1), f"{lift:.2f}")
    check("3 wing share 0.607 at 14 m/s", near(lift / w, f["lift_share_at_vmin"], 0.01))
    tr = (w - lift) / 4
    v0 = vh(tr, 13 * 0.0254)
    vi = v0
    for _ in range(30):
        vi = v0 ** 2 / math.sqrt(14 ** 2 + vi ** 2)
    check("3 Glauert vi 1.36 m/s at 14 m/s", near(vi, 1.36, 0.01), f"{vi:.3f}")
    pw = 4 * (1.15 * tr * vi + f["p0"]) / 0.791
    check("3 lift power 72 W at 14 m/s", near(pw, f["p_lift_at_vmin"], 1.0), f"{pw:.1f}")
    check("3 forward transition 9.56 s, 114.9 m", f["t_done"] == 9.56 and f["x_done"] == 114.9)
    b = t["back"]
    check("3 braking at 2 m/s^2: 8 s, 64 m", b["decel_2"]["t"] == 8.0 and near(
        16 ** 2 / 4, b["decel_2"]["x"], 0.5))
    check("3 drag alone is slower: 202 m to 8 m/s", b["drag_only_to_8"]["x"] > 3 * 64)
    co = t["corridor"]
    check("3 hover tilt limit acos(1/2) = 60 deg", near(math.degrees(math.acos(0.5)),
                                                         co["band_at"]["0"][1], 0.5))
    check("3 fully forward from 10.5 m/s", co["v_first_fully_forward"] == 10.5)


def sitl():
    q = j("qsitl.json")
    g, p = q["mission_good"], q["mission_poor"]
    gw, p_ = g["vtol_wh"], p["vtol_wh"]
    check("4 good plan saves 42 % of VTOL energy", near(1 - gw / p_, 0.42, 0.01))
    ph = g["phases"]
    total = sum(v["wh"] for k, v in ph.items() if k != "fixed-wing flight")
    check("4 good plan phases add to 8.0 Wh", near(total, gw, 0.1), f"{total:.2f}")
    check("4 airbrake at 40 m (good) and 120 m (poor)", near(g["airbrake_h"], 40, 0.5)
          and near(p["airbrake_h"], 120, 0.5))
    check("4 transition roll 13 deg against 45 deg", g["transition_roll_max"] < 15
          and p["transition_roll_max"] >= 44)
    check("4 touchdown within 0.1 m at 0.5 m/s", g["touchdown"]["miss_m"] < 0.1
          and g["touchdown"]["sink_ms"] <= 0.5)
    texts = [t for _s, t in p["marks"]]
    check("4 poor plan: assistance fired at 20.6 m/s",
          "Transition started airspeed 20.6" in texts)
    v1, v2 = q["vane"]["first"], q["vane"]["second"]
    check("4 weathervane: no motor at a limit, rocking gone", v2["at_limit"] == 0
          and v2["roll_swing"] < 0.5 and v1["roll_swing"] > 15)
    check("4 weathervane: nose 13 deg off the east wind", near(90 - v2["yaw"], 13.2, 0.5))
    c3 = q["vane_cant3"]["second"]
    check("4 cant 3: heading 62 deg off the wind, 468 W", near(90 - c3["yaw"], 61.8, 0.5)
          and c3["w"] == 468)
    cant = 10.16 * math.sin(math.radians(3)) * math.hypot(0.37, 0.40)
    check("4 cant torque 0.29 N m vs 0.17 N m reaction (x 2.7)", near(cant, 0.29, 0.01)
          and near(cant / (0.0166 * 10.16), 1.7, 0.1), f"{cant:.3f}")
    m = q["motor"]
    gl = 15 * 15 / m["glide"]["h_lost"]
    check("4 glide ratio about 9.5 (L/D 10.1)", near(gl, 9.5, 0.2), f"{gl:.2f}")
    reach = (0.2 * 194.4 - m["land"]["wh"]) / m["return_"]["wh"] * m["dist_home_m"] / 1000
    check("4 reserve reaches about 2.4 km", near(reach, 2.4, 0.1), f"{reach:.2f}")


def multi():
    m = j("multi.json")
    c = m["coaxial"]
    check("5 coaxial upper 69.0 W = T vh", near(10 * c["vh"], c["p_upper"], 0.05))
    check("5 coaxial pair 1.35 x isolated", near(c["kappa_int"], 1.35, 0.005))
    check("5 shared disc sqrt 2", near(c["coplanar"], math.sqrt(2), 0.001))
    eff = (c["p_upper"] / c["p_lower"]) ** (2 / 3)
    check("5 lower rotor efficiency 0.70", near(eff, 0.70, 0.005), f"{eff:.3f}")
    t = m["tricopter"]
    tt = 1.9 * G0 / 3
    d = math.degrees(math.asin(0.0163 * tt / (tt * 0.30)))
    check("5 tricopter trim tilt 3.1 deg", near(d, t["trim_tilt_deg"], 0.02), f"{d:.2f}")
    check("5 tricopter yaw 0.83 N m vs quad 0.091", t["yaw_tilt_nm"] == 0.83
          and t["yaw_quad_nm"] == 0.091)
    r = m["redundancy"]
    check("5 quad and PNPNPN never fault-tolerant", r["quad X"]["tw_needed_one_failed"] is None
          and r["hexa PNPNPN"]["tw_needed_one_failed"] is None)
    check("5 octo from T/W 1.45, X8 1.95, Y6 2.9", (r["octo"]["tw_needed_one_failed"],
          r["coaxial X8"]["tw_needed_one_failed"], r["Y6"]["tw_needed_one_failed"]) ==
          (1.45, 1.95, 2.9))
    for row in m["tether"]["rows"]:
        rr = 0.1 * row["volts"] ** 2 / 1200
        a = 1.72e-8 * 220 / rr * 1e6
        check(f"5 tether {row['volts']:g} V: {a:.3f} mm^2", near(a, row["mm2"], 0.01 *
                                                                  row["mm2"]))
    rows = {r_["volts"]: r_ for r_ in m["tether"]["rows"]}
    check("5 copper mass falls as 1/V^2", near(rows[400]["copper_kg"] / rows[800]["copper_kg"],
                                               4.0, 0.05))


def energy():
    e = j("energy.json")
    sc = {round(s["k"], 2): s for s in e["scaling"]}
    check("6 endurance k^-0.5: 1.41 at k 0.5", near(0.5 ** -0.5, sc[0.5]["endurance_same_fm"],
                                                   0.005))
    check("6 with FM: 1.41 x 0.561 / 0.69 = 1.15", near(0.5 ** -0.5 * 0.561 / 0.69,
                                                       sc[0.5]["endurance_rel"], 0.005))
    check("6 half-size mass 238 g", near(1.902 * 0.125, sc[0.5]["mass_kg"], 0.001))
    check("6 agility 1/k", near(sc[0.5]["ang_acc_rel"], 2.0, 0.01))
    s = e["sources"]
    h2 = 1.5 / 0.5 + 0.5 + 3.0 / 0.5 / 33.3 / 0.05
    gen = 1.5 * 2 + 0.5 + 3.0 / 0.18 / 12.2 * 1.15
    m2 = s["mass_at"]["2 h"]
    check("6 2 h: battery 14.3, H2 7.1, petrol 5.1 kg", near(3000 / 210.4, m2["battery"], 0.05)
          and near(h2, m2["hydrogen"], 0.05) and near(gen, m2["petrol"], 0.05),
          f"{h2:.2f} {gen:.2f}")
    check("6 crossovers 0.65 h (H2), 0.55 h (petrol)", s["h2_beats_battery_after_h"] == 0.65
          and s["gen_beats_battery_after_h"] == 0.55)
    el = math.radians(90 - 28.61 + 23.44)
    am = 1 / math.sin(el)
    g = 1.1 * 1353 * 0.7 ** (am ** 0.678) * math.sin(el)
    pw = g * 0.5 * 0.8 * 0.22 * 0.95
    sj = e["solar"]["21 June"]
    check("6 June noon 86.7 W on RD-3's wing", near(pw, sj["peak_w"], 0.3), f"{pw:.1f}")
    check("6 night 720 Wh = 3.42 kg of packs", near(sj["night_wh"] / 210.4, sj["night_pack_kg"],
                                                    0.01))
    check("6 December never self-powered", e["solar"]["21 December"]["hours_self_powered"] == 0)
    check("6 June day 682 Wh < 24 h x 69.6 W", sj["day_wh"] < 24 * 69.6)


def sources():
    txt = "\n".join(p_.read_text() for p_ in sorted(SRC.glob("*.md")))
    for q in (
        "2,000 feet higher than planned",
        "250 percent the acceptable rate",
        "8-\n    to 15- knot tailwind",
        "Four crewman and their 15 passengers died on impact.",
        "should have\n    waved off",
        "I personally think this will be very hard to do",
        "roughly Vz/vh = -0.5 to -1.5",
        "V/vh = 1.8 or so at autorotation",
        "VxC 0.75",
        "The vortex doubles the lift generated by the seeds",
        "Science 324, 1438",
        "82-foot wingspan",
        "weighs just over 165 pounds",
        "After 64 days in flight",
        "67 days, 6 hours and 52 minutes",
        "at an altitude of 75,000ft",
        "ArduPlane V4.7.3",
        "If unsure then set to 3 m/s below the minimum",
        "assist.angle, 30",
        "initially aim for current altitude",
        "we only do weathervaning in modes where we are doing VTOL",
        "Transition started",
    ):
        check(f"7 source notes contain: {q.split()[0]} ... {q.split()[-1]}", q in txt)


def main():
    for f in (rotor, sizing, transition, sitl, multi, energy, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
