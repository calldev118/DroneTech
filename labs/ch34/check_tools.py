"""Section 34.10: check the chapter's numbers against the sources and against each other.

    tools/sitl/venv/bin/python labs/ch34/check_tools.py      # a few seconds (labs run once)

 1  planners: Dijkstra and A* agree, A*'s saving, weighted A*'s bound, the shortest
    path in the open plane, RRT against RRT*, the potential field's trap, Q-learning's
    cost (Lab 34.1)
 2  trajectories: stop-and-go by hand, the lean angle, minimum snap's continuity,
    the corner speed limit, the SITL flights (Lab 34.2)
 3  behaviour trees: the engine's rules on small trees, and the six flights (Lab 34.3)
 4  the pre-flight check: the braking margin, the energy sum by hand, the six plans
    (Lab 34.4, part 1)
 5  avoidance: the fence cases and the poles, and why 10 m/s cannot work with a
    12 m camera (Lab 34.4, part 2)
 6  GNSS lost: no source, optical flow, VIO (Lab 34.5)
 7  many drones: CAPT's bound, the naive order, the Orlando replay and the check that
    stops it, the four-drone flight (Lab 34.6)
 8  the quotations and facts from the web used in the text are in the saved sources
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
sys.path.insert(0, str(HERE))
OK = []
G0 = 9.80665


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def has(*texts):
    t = " ".join((SRC / "web-facts.md").read_text().split())
    return all(" ".join(x.split()) in t for x in texts)


def planners():
    d = j("planners.json")
    T = {r["planner"]: r for r in d["table"]}
    dj, a = T["Dijkstra"], T["A*"]
    check("1 A* finds Dijkstra's length (same grid cost) within 1 m",
          abs(dj["length_m"] - a["length_m"]) < 1.0, f"{dj['length_m']} / {a['length_m']}")
    check("1 A* expands under a third of Dijkstra's cells",
          a["work"] < dj["work"] / 3, f"{a['work']} / {dj['work']}")
    w = T["A*, weight 2"]
    check("1 weight-2 A*: at most 2x the best, in far fewer expansions",
          w["length_m"] <= 2 * dj["length_m"] and w["work"] < a["work"] / 10,
          f"{w['length_m']} m, {w['work']} cells")
    vg, sc = T["visibility graph"], T["A* + shortcut"]
    check("1 visibility graph = A* + shortcut (to 0.5 m), above the straight line",
          abs(vg["length_m"] - sc["length_m"]) < 0.5
          and vg["length_m"] > d["map"]["straight_m"],
          f"{vg['length_m']} / {sc['length_m']} / {d['map']['straight_m']}")
    check("1 every planner keeps 5 m clear except weighted A* (grid erosion)",
          all(r["clearance_m"] >= 4.99 for k, r in T.items() if k != "A*, weight 2")
          and w["clearance_m"] < 5.0)
    rr, rs = d["rrt"], d["rrt_star"]
    check("1 RRT always finds a path; RRT* shorter, slower",
          rr["found"] == rr["of"] and rs["median_m"] < rr["median_m"]
          and rs["median_ms"] > 10 * rr["median_ms"],
          f"{rr['median_m']} m {rr['median_ms']} ms / {rs['median_m']} m {rs['median_ms']} ms")
    pf = d["potential"]
    check("1 potential field: trapped in the U from START, fine from START2",
          not pf["from_start"]["reached"] and pf["from_start2"]["reached"]
          and pf["from_start"]["stuck_at"][1] > 395,
          f"stuck at {pf['from_start']['stuck_at']}")
    q = d["qlearning"]
    check("1 Q-learning: no shorter than coarse A*, and hundreds of times the work",
          q["hit"]["length"] >= q["astar_coarse_m"] - 0.1
          and q["total_steps"] > 500 * q["astar_coarse_expanded"],
          f"{q['hit']['length']:.1f} m, {q['total_steps']} steps vs {q['astar_coarse_expanded']}")
    check("1 optimistic Q-learning never settles", not d["qlearning_optimistic"]["greedy_found_goal"])
    occ = d["map"]
    check("1 map: 400 x 250 cells, 11.8 % blocked",
          occ["cells"] == 400 * 250 and round(occ["blocked_share"], 3) == 0.118)


def trajectories():
    d = j("minsnap.json")
    legs, v, a = d["route"]["legs_m"], 10.0, 2.5
    t = sum(L / v + v / a for L in legs)               # every leg L/v + v/a
    check("2 stop-and-go by hand: sum(L/v + v/a) = 81.5 s", round(t, 1) == d["stop_and_go_s"]
          == 81.5, f"{t:.2f}")
    check("2 lean at 2.5 m/s^2 = atan(2.5/9.81) = 14.3 deg",
          round(math.degrees(math.atan(a / G0)), 1) == d["snap_timed"]["tilt_deg"] == 14.3)
    k = d["k_compare"]
    check("2 minimum jerk and snap: jerk continuous; minimum acceleration: jerk jumps",
          k["snap"]["jerk_jump_max"] < 0.01 and k["jerk"]["jerk_jump_max"] < 0.01
          and k["acceleration"]["jerk_jump_max"] > 0.05)
    check("2 snap with timing search beats d/v timing; rounding corners beats stop-and-go",
          d["snap_timed"]["duration_s"] < d["snap_plain"]["duration_s"]
          and d["snap_rounded"]["duration_s"] < d["stop_and_go_s"],
          f"{d['snap_plain']['duration_s']} / {d['snap_timed']['duration_s']} / "
          f"{d['snap_rounded']['duration_s']}")
    check("2 corner speed limit sqrt(a R): R = 10 m gives 5 m/s",
          math.sqrt(a * 10.0) == 5.0)
    s = d["sitl"]
    check("2 SITL: spline corners within 0.3 m; WP corners cut 1.5-2 m",
          max(s["auto_spline"]["corner_miss_m"]) <= 0.3
          and all(1.5 <= c <= 2.0 for c in s["auto_wp"]["corner_miss_m"]))
    from shapely import geometry as SG
    z = np.load(RES / "minsnap.npz")
    route = SG.LineString([(q[0], q[1]) for q in z["wps"]])
    off = {k_: max(route.distance(SG.Point(*q)) for q in z[f"{k_}_ne"])
           for k_ in ("auto_wp", "auto_spline", "guided_snap")}
    check("2 SITL: the spline swings 28.5 m off the straight route; WP 1.6 m, snap 3.4 m",
          round(off["auto_spline"], 1) == 28.5 and off["auto_wp"] < 2.0
          and off["guided_snap"] < 4.0, f"{ {k_: round(v_, 1) for k_, v_ in off.items()} }")
    check("2 SITL: guided minimum snap tracked within 1 m, all three within 5 s",
          s["guided_snap"]["track_err_max_m"] < 1.0
          and max(r["route_s"] for k_, r in s.items()) - min(r["route_s"] for k_, r in s.items()) < 5,
          f"{[s[k_]['route_s'] for k_ in s]}")


def behaviour():
    import bt as B
    log = []

    class Once(B.Action):
        def __init__(self, name, n):
            super().__init__(name)
            self.n, self.left = n, n

        def start(self, bb):
            self.left = self.n

        def poll(self, bb):
            self.left -= 1
            return B.RUNNING if self.left > 0 else B.SUCCESS

        def stop(self, bb):
            bb["halted"].append(self.name)
    bb = {"ok": True, "halted": [], "t": 0}
    seq = B.Sequence("s", [B.Condition("ok?", lambda b: b["ok"]), Once("job", 3)],
                     memory=False).attach(log)
    r = [seq.tick(bb) for _ in range(2)]
    bb["ok"] = False
    r.append(seq.tick(bb))
    check("3 a reactive sequence halts its running job when its condition fails",
          r == [B.RUNNING, B.RUNNING, B.FAILURE] and bb["halted"] == ["job"], f"{r}")
    fb = B.Fallback("f", [B.Condition("no", lambda b: False), Once("plan B", 1)])
    check("3 a fallback tries plan B when plan A fails", fb.tick(bb) == B.SUCCESS)
    mem = B.Sequence("m", [Once("a", 1), Once("b", 2)])
    r = [mem.tick(bb) for _ in range(2)]
    check("3 a sequence with memory resumes at the running child", r == [B.RUNNING,
                                                                       B.SUCCESS])
    d = j("bt.json")
    n = d["nominal"]
    check("3 nominal: SUCCESS, four pictures, never in the school",
          n["tree"][1] == "SUCCESS" and len(n["captured"]) == 4
          and n["metres_in_school"] == 0.0, f"closest {n['closest_to_school_m']} m")
    r1, r3 = d["fc_rtl"], d["fc_smartrtl"]
    check("3 the autopilot's RTL flies through the school; SmartRTL does not",
          r1["metres_in_school"] > 10 and r3["metres_in_school"] == 0.0
          and "RTL" in r1["modes"] and "SMART_RTL" in r3["modes"],
          f"{r1['metres_in_school']} m / {r3['metres_in_school']} m")
    e = d["bt_energy"]
    check("3 the tree's energy check brings RD-2 home before the failsafe fires",
          any("energy short" in x for _, x in e["events"])
          and not any("ailsafe" in x or "is low" in x for x in e["autopilot_texts"])
          and e["metres_in_school"] == 0.0
          and e["left_at_landing_mah"] > 1680, f"{e['left_at_landing_mah']} mAh left")
    rp = d["replan"]
    check("3 replan: the crane is avoided and the job still succeeds",
          rp["tree"][1] == "SUCCESS" and rp["closest_to_crane_m"] > 5.0,
          f"{rp['closest_to_crane_m']} m")
    nr = d["bt_energy_noresend"]
    check("3 without re-sending the target the drone hovers until the autopilot's failsafe",
          "RTL" in nr["modes"] and any("is low" in x for x in nr["autopilot_texts"]))


def precheck():
    import rd2_precheck as PC
    L = PC.RD2
    check("4 braking margin 10^2/(2 x 2.5) + 2 = 22 m",
          L["wp_spd"] ** 2 / (2 * L["wp_acc"]) + L["gnss"] == 22.0)
    pc = j("avoid.json")["precheck"]
    want = dict(survey="PASS", ch25_square="FAIL", school_leg="FAIL", detour="PASS",
                too_high="FAIL", big_survey="FAIL")
    got = {k: v["verdict"] for k, v in pc.items()}
    check("4 verdicts of the six plans", got == want, f"{got}")
    fails = {k: [r["rule"][0] for r in v["rules"] if r["result"] == "FAIL"]
             for k, v in pc.items()}
    check("4 each plan fails for the reason it was written",
          fails["ch25_square"] == ["1"] and fails["school_leg"] == ["3"]
          and fails["too_high"] == ["2"] and fails["big_survey"] == ["5"], f"{fails}")
    plan = PC.read_plan(RES / "plans" / "big_survey.plan")
    route = plan[1] if isinstance(plan, tuple) else plan["route"]
    pts = [(0.0, 0.0)] + [(r[0], r[1]) if r[2] is not None else (0.0, 0.0) for r in route]
    length = sum(math.dist(p, q) for p, q in zip(pts[:-1], pts[1:]))
    legs = len(pts) - 1
    t = length / 10 + 30 / 2.5 + 30 / 1.0 + legs * 10 / 2.5
    need = t * 15 / 3.6
    check("4 big survey by hand: about 34 min and 8,590 mAh; 6,720 usable",
          abs(t / 60 - 34.3) < 0.2 and abs(need - 8587) < 30,
          f"{length:.0f} m, {legs} legs, {t / 60:.1f} min, {need:.0f} mAh")
    usable = (8400 - 1680) / 15 * 3.6 / 60
    check("4 RD-2's usable hover time to BATT_LOW_MAH: 26.9 min", round(usable, 1) == 26.9)


def avoidance():
    d = j("avoid.json")
    check("5 the plain fence: ArduPilot arms, flies in, breach, RTL",
          d["fence_plain"]["metres_in_school"] > 10 and "RTL" in d["fence_plain"]["modes"]
          and any("breached" in x for x in d["fence_plain"]["texts"]))
    check("5 Dijkstra (OA_TYPE 2) goes round: never inside, about 7.5 m clear",
          d["fence_oa"]["metres_in_school"] == 0.0 and d["fence_oa"]["closest_to_school_m"] > 5)
    through = [k for k in d if k.startswith("poles") and d[k]["closest_to_pole_m"] < 0]
    check("5 into a pole: no avoidance, and 10 m/s with either look-ahead",
          {"poles_plain", "poles_br10", "poles_br10_la10"} <= set(through), f"{sorted(through)}")
    rep = {c: [x["closest_to_pole_m"] for x in v] for c, v in d.get("repeats", {}).items()}
    five = [c for c in rep if c != "poles_br3"]
    check("5 at 5 m/s every setting hits or nearly hits (< 0.5 m) in one of three flights",
          len(five) == 4 and all(len(rep[c]) == 3 and min(rep[c]) < 0.5 for c in five),
          f"{ {c: rep[c] for c in five} }")
    check("5 look-ahead 15 m hits in more flights than 10 m",
          sum(g < 0 for g in rep.get("poles_br5", [])) > sum(g < 0 for g in rep.get("poles_br5_la10", [])))
    check("5 at 3 m/s all three flights clear by more than 5 m",
          len(rep.get("poles_br3", [])) == 3 and min(rep["poles_br3"]) > 5, f"{rep.get('poles_br3')}")
    v, a, rng = 10.0, 2.5, 12.0
    check("5 10 m/s: braking 20 m > 12 m camera; 5 m/s: 5 m < 12 m",
          v * v / (2 * a) > rng and 5.0 ** 2 / (2 * a) < rng)
    side = 1.5 + 5.0                                   # pole radius + OA margin
    check("5 swerving 6.5 m in the 1.2 s a 12 m camera gives at 10 m/s needs 9 m/s^2",
          round(2 * side / (rng / v) ** 2, 1) == 9.0)


def gnss():
    d = j("gpsdenied.json")
    check("6 no source: EKF failsafe lands RD-2 far from home",
          "LAND" in d["none"]["modes"] and d["none"]["touchdown_from_home_m"] > 10
          and any("EKF Failsafe" in x for _, x in d["none"]["texts"])
          and 14 <= d["none"]["mode_change_s"] <= 18,
          f"{d['none']['touchdown_from_home_m']} m, LAND after {d['none']['mode_change_s']} s")
    check("6 optical flow at 10 m: home within 1.5 m",
          d["flow"]["switch"] == "MAV_RESULT_ACCEPTED"
          and d["flow"]["touchdown_from_home_m"] < 1.5)
    v = d["vio"]
    check("6 VIO: the miss equals the odometry's own drift (1 % of 300 m = 3 m)",
          abs(v["touchdown_from_home_m"] - v["vio_drift_m"]) < 0.5
          and abs(v["vio_drift_m"] - 0.01 * v["vio_travelled_m"]) < 0.05,
          f"{v['touchdown_from_home_m']} / {v['vio_drift_m']} m")
    check("6 flow at 30 m: lands home, but its belief wandered further",
          d["flow30"]["touchdown_from_home_m"] < 1.5
          and d["flow30"]["max_gap_m"] > d["flow"]["max_gap_m"])


def swarm():
    d = j("swarm.json")
    cr = d["capt_random"]
    check("7 CAPT bound: closest approach >= spacing / sqrt(2) in 300 random cases",
          cr["worst_ratio"] >= cr["bound"], f"{cr['worst_ratio']} >= {cr['bound']}")
    check("7 the show: CAPT keeps 1.44 m (bound 1.41); index order has 62 pairs < 1 m",
          d["capt"]["min_sep_m"] >= d["capt"]["bound_m"] and d["capt"]["pairs_under_1m"] == 0
          and d["naive"]["pairs_under_1m"] > 0 and d["capt"]["sum_sq"] < d["naive"]["sum_sq"])
    o = d["orlando"]
    check("7 Orlando's errors on our show: collisions (pairs under 1 m)",
          o["pairs_under_1m"] > 10 and o["min_sep_m"] < 0.5, f"{o['pairs_under_1m']} pairs")
    off = math.hypot(*[5.0, 0.0])
    corner = math.hypot(9, 9) * 2 * math.sin(math.radians(3.5))    # 7 deg at the grid's corner
    check("7 drones up to 6 m off their slots: 5 m centre + 1.6 m from 7 deg at a corner",
          abs(o["worst_drone_to_slot_m"] - 6.0) < 0.1 and round(off + corner, 1) >= 6.0,
          f"{o['worst_drone_to_slot_m']} m; corner {corner:.2f} m")
    b, g = d["check_bad"], d["check_good"]
    check("7 the slot check stops the bad set-up and passes the good one",
          not b["passed"] and g["passed"] and round(b["heading_error_deg"], 1) == 7.0)
    tol = {(r["offset_m"], r["heading_deg"]): r["worst_pairs_under_1m"] for r in d["tolerance"]}
    check("7 survives 0.5 m with 2 deg; not 1 m with 1 deg, nor 2 m; 7 deg alone: none",
          tol[(0.5, 2.0)] == 0 and tol[(1.0, 1.0)] > 0 and tol[(2.0, 0.0)] > 0
          and tol[(0.0, 7.0)] == 0)
    rim = 2 * math.hypot(40, 22) * math.sin(math.radians(3.5))
    check("7 but 7 deg moves the wheel's rim 5.6 m in the sky", round(rim, 1) == 5.6,
          f"{rim:.2f} m")
    s = d["sitl"]
    check("7 four RD-2s: crossing order to 0.1 m; CAPT order 2.8 m planned, 2.77 flown",
          s["worst"]["flown_min_sep_m"] < 0.5 and s["capt"]["flown_min_sep_m"] > 2.5
          and s["capt"]["sum_sq"] < s["worst"]["sum_sq"] and not s["alarms"])
    m = 0.635 + 0.415
    check("7 the Orlando drone: about 1.05 kg; 470 J at 29.9 m/s, 260 J at 22.2 m/s",
          round(0.5 * m * 29.9 ** 2, -1) == 470 and round(0.5 * m * 22.2 ** 2, -1) == 260)


def sources():
    check("8 NTSB DCA25LA065: the errors", has(
        "approximate 5-meter (16.4-ft) displacement", "rotated by about 7°",
        "only 498 drones were selected rather than 500", "off by about 18 meters or 59 ft",
        "from 5 meters (about 16.4 ft) to 1 meter (3.28 ft) 12 days before the accident",
        "the geofence margin had not been updated and was set to 5 meters (16.4 ft)",
        "moved the show and geo hard fence closer to the audience"))
    check("8 NTSB: the drone, the injury, the cause, the fixes", has(
        "29.9 meters per second", "not equipped with collision avoidance technologies",
        "A minor child was impacted in the face and chest",
        "lacked a formal requirement for independent verification",
        "failure to locate the drone show center position", "15-minute show-ready",
        "155 feet", "Original Publish Date: September 15, 2026"))
    check("8 Beating Retreat 2022 (The Quint)", has(
        "a 1,000-drone display marked the grand finale of the Beating Retreat",
        "BotLab Dynamics – the IIT Delhi incubated startup"))
    check("8 Swift (Nature 2023)", has(
        "Swift wins 5 out of 9 races against A. Vanover", "half a second",
        "forming a lap of 75 m in length", "Swift was not trained to recover after a crash.",
        "40 ms for Swift versus an average of 220 ms"))
    check("8 India's UTM framework (2021)", has(
        "up to 1000 feet above ground level", "primarily responsible for segregating",
        "Strategic Deconfliction", "Dynamic Deconfliction", "Conformance Monitoring",
        "less than 100 metres", "giving way to manned aircraft",
        "facilitate the static separation", "during the flight planning stage",
        "real-time telemetry"))
    check("8 papers: Mellinger 2011, CAPT 2014, A* 1968, RRT 1998, Khatib 1986", has(
        "ICRA 2011, pp. 2520–2525", "IJRR 33(1), 98–112, 2014", "IEEE Trans. SSC 4(2), 1968",
        "TR 98-11", "IJRR 5(1), 1986"))


if __name__ == "__main__":
    for part in (planners, trajectories, behaviour, precheck, avoidance, gnss, swarm,
                 sources):
        try:
            part()
        except (FileNotFoundError, KeyError) as e:
            check(f"{part.__name__}: results missing (run the lab first)", False, repr(e))
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)
