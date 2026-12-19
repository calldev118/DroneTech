"""Lab 34.4: check the mission before take-off, then avoid what the check cannot see.

Part 1, the pre-flight check (rd2_precheck.py, no simulator), on six plans written to
results/plans/ as QGroundControl files:
    survey        Chapter 28's real RD-2 survey (rd2_survey.plan)
    ch25_square   Chapter 25's square with the fence cut to 250 m (its corner is 283 m out)
    school_leg    both waypoints outside the school, the leg between them through it
    detour        the same with the visibility-graph corners added, there and back,
                  ending with LAND at home
    too_high      one waypoint at 118 m
    big_survey    40 lanes of 400 m

Part 2, RD-2 in ArduCopter 4.7.3 SITL (5x real speed):
    fence_plain   school_leg flown in AUTO, the school uploaded as an exclusion fence,
                  no path planning (OA_TYPE 0): ArduPilot arms and flies into it
    fence_oa      the same with OA_TYPE 2 (Dijkstra around fences), OA_MARGIN_MAX 10
    poles_plain   a straight leg north through a row of three poles (1.5 m radius,
                  8 m apart) that the fence does not know about; the stereo camera
                  reports them but path planning is off (OA_TYPE 0)
    poles_br5     BendyRuler (OA_TYPE 1) at 5 m/s with its defaults (look-ahead 15 m,
                  margin 5 m), fed by a simulated stereo camera: R203's 12 m range, a
                  70 degree field of view (ASSUMED), depth noise 0.45 m x (z / 12 m)^2,
                  sent as OBSTACLE_DISTANCE at 10 Hz (PRX1_TYPE 2)
    poles_br10    the same at 10 m/s
    poles_br3     the same at 3 m/s
    poles_br5_la10, poles_br10_la10
                  look-ahead cut to 10 m, inside the camera's 12 m, at 5 and 10 m/s
    poles_br5_la10_m3, poles_br5_la10_m5_fov120
                  then a 3 m margin, or a 120 degree camera
    (any case name of the form poles_br<speed>[_la<m>][_m<m>][_fov<deg>] can be flown)

    tools/sitl/venv/bin/python labs/ch34/avoid_lab.py            # about 12 minutes
    tools/sitl/venv/bin/python labs/ch34/avoid_lab.py check      # part 1 only
    tools/sitl/venv/bin/python labs/ch34/avoid_lab.py repeat     # about 15 minutes
The repeat run flies the borderline cases (REPEAT) twice more, with camera noise seeds 2
and 3, because SITL's timing makes every flight a little different; Table 34.5 gives
the closest gap of all three flights.
Writes results/avoid.json, results/avoid.npz and results/plans/*.plan (Figure 34.7).
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from shapely import geometry as G

import rd2_precheck as PC

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
HOME = (28.6129, 77.2295, 216.0)                     # the book's Delhi home
SCHOOL = [(20, 120), (100, 120), (100, 200), (20, 200)]
POLES = [(100.0, -8.0), (100.0, 0.0), (100.0, 8.0)]  # north, east (m)
POLE_R = 1.5
FOV, STEP, RANGE = 70.0, 5.0, 12.0                    # degrees, degrees, metres
WP, RTL, TO = PC.WAYPOINT, PC.RTL, PC.TAKEOFF


def plans():
    import importlib.util
    d = OUT / "plans"
    d.mkdir(exist_ok=True)
    school = dict(circles=[], polygons=[(False, SCHOOL)])
    cases = {}
    cases["survey"] = (HERE.parent / "ch28" / "results" / "rd2_survey.plan", {})
    sq = [(0, 0, 30, TO), (200, 0, 30, WP), (200, 200, 30, WP), (0, 200, 30, WP), (0, 0, 0, RTL)]
    PC.write_plan(d / "ch25_square.plan", HOME, sq)
    cases["ch25_square"] = (d / "ch25_square.plan", dict(fence_radius=250.0))
    leg = [(0, 0, 30, TO), (60, 280, 30, WP), (170, 320, 30, WP), (0, 0, 0, RTL)]
    PC.write_plan(d / "school_leg.plan", HOME, leg, school)
    cases["school_leg"] = (d / "school_leg.plan", {})
    spec = importlib.util.spec_from_file_location("bt_lab", HERE / "bt_lab.py")
    vis = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vis)
    path = vis.vis_path((0.0, 0.0), (60.0, 280.0), [SCHOOL])
    back = vis.vis_path((170.0, 320.0), (0.0, 0.0), [SCHOOL])
    det = ([(0, 0, 30, TO)] + [(n, e, 30, WP) for n, e in path[1:]] + [(170, 320, 30, WP)]
           + [(n, e, 30, WP) for n, e in back[1:-1]] + [(0, 0, 0, PC.LAND)])
    PC.write_plan(d / "detour.plan", HOME, det, school)
    cases["detour"] = (d / "detour.plan", {})
    hi = [(0, 0, 30, TO), (150, 0, 118, WP), (150, 100, 30, WP), (0, 0, 0, RTL)]
    PC.write_plan(d / "too_high.plan", HOME, hi)
    cases["too_high"] = (d / "too_high.plan", {})
    big = [(0, 0, 30, TO)]
    for k in range(40):
        e = -200 + 10 * k
        big += [(-200 if k % 2 == 0 else 200, e, 30, WP), (200 if k % 2 == 0 else -200, e, 30, WP)]
    big.append((0, 0, 0, RTL))
    PC.write_plan(d / "big_survey.plan", HOME, big)
    cases["big_survey"] = (d / "big_survey.plan", {})
    out = {}
    for name, (f, lim) in cases.items():
        r = PC.check(f, lim)
        out[name] = dict(verdict=PC.verdict(r), rules=r, limits=lim)
        print(name, PC.verdict(r), [x["rule"] for x in r if x["result"] != "PASS"])
    return out, dict(detour=np.array(path + back[1:]))


# ----------------------------------------------------------------- simulated stereo
def stereo_ranges(n, e, yaw_deg, rng, fov=FOV):
    """OBSTACLE_DISTANCE distances (cm) for 5-degree sectors across the field of view."""
    out = [65535] * 72
    k = 0
    for th in np.arange(-fov / 2 + STEP / 2, fov / 2, STEP):
        a = math.radians(yaw_deg + th)
        u = np.array([math.cos(a), math.sin(a)])            # north, east
        best = math.inf
        for c in POLES:
            d = np.array([n - c[0], e - c[1]])
            b = float(d @ u)
            disc = b * b - (float(d @ d) - POLE_R ** 2)
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0 < t < best:
                    best = t
        if best <= RANGE:
            z = best + rng.normal(0.0, 0.45 * (best / RANGE) ** 2)
            out[k] = int(max(20, round(100 * z)))
        else:
            out[k] = int(100 * RANGE) + 1                  # "no obstacle"
        k += 1
    return out


def variant(case):
    """poles_br<speed>[_la<lookahead>][_m<margin>][_fov<degrees>]"""
    v = dict(spd=float(re.search(r"br(\d+)", case).group(1)), la=15.0, m=5.0, fov=FOV)
    for key, val in re.findall(r"_(la|m|fov)(\d+)", case):
        v[key] = float(val)
    return v


def fly(case, seed=1):
    import sim34 as X
    p = dict(WP_ACC=2.5)
    v = variant(case) if case.startswith("poles_br") else dict(spd=5.0, la=15.0, m=5.0,
                                                               fov=FOV)
    if case.startswith("fence"):
        p.update(FENCE_TYPE=7, OA_TYPE=2 if case == "fence_oa" else 0, OA_MARGIN_MAX=10)
    if case.startswith("poles"):
        p.update(WP_SPD=v["spd"], PRX1_TYPE=2, OA_TYPE=0 if case == "poles_plain" else 1,
                 OA_MARGIN_MAX=v["m"], OA_BR_LOOKAHEAD=v["la"])
    rng = np.random.default_rng(seed)
    with X.rd2(f"avoid-{case}", params=p) as s:
        last = [-1.0]

        def stereo(t):
            """The companion's depth camera: on from power-up, as on the real drone
            (ArduPilot will not arm with PRX1_TYPE set and no data: 'PRX1: No Data')."""
            if t - last[0] >= 0.1:
                last[0] = t
                d = stereo_ranges(s.s["n"], s.s["e"], s.s["yaw"], rng, v["fov"])
                s.link.mav.obstacle_distance_send(
                    int(t * 1e6), X.MAV.MAV_DISTANCE_SENSOR_UNKNOWN, d, 0, 20,
                    int(100 * RANGE), STEP, -v["fov"] / 2 + STEP / 2,
                    X.MAV.MAV_FRAME_BODY_FRD)
        if case.startswith("poles"):
            s.on_tick = stereo
        s.ready()
        if case.startswith("fence"):
            up_f = X.gcs.upload(s.link, X.fence_items(s.link, polygons=[("out", SCHOOL)]),
                                mission_type=X.MAV.MAV_MISSION_TYPE_FENCE)
            wps = [(60, 280, 30), (170, 320, 30)]
        else:
            up_f = dict(ok=True)
            wps = [(200, 0, 30)]
        up = X.gcs.upload(s.link, X.mission(s.link, wps, 30.0))
        s.mode("GUIDED")
        arm = s.arm()
        t0 = s.s["t"]
        s.mode("AUTO")
        s.command(X.MAV.MAV_CMD_MISSION_START, 0, 0)
        step = None
        end = wps[-1]
        if case.startswith("fence"):
            done = s.run_until(lambda st: not st["armed"], 600, step=step)
        else:
            done = s.run_until(lambda st: math.hypot(st["n"] - end[0], st["e"] - end[1]) < 2.0,
                               200, step=step)
            s.run_for(3.0, step=step)
        T = s.table(t0)
        P = np.c_[T["n"], T["e"]]
        fly_ = T["armed"] > 0
        names = {**X.S.MODES, 21: "SMART_RTL"}
        modes = []
        for m in T["mode"][fly_]:
            nm = names.get(int(m), str(int(m)))
            if not modes or modes[-1] != nm:
                modes.append(nm)
        r = dict(case=case, settings=v if case.startswith("poles") else None, armed=arm, upload=bool(up["ok"]), fence_upload=bool(up_f["ok"]),
                 finished=bool(done), modes=modes,
                 texts=[x for _, x in s.texts if any(w in x for w in
                                                    ("ence", "OA", "Dijkstra", "Bendy",
                                                     "avoid", "Avoid", "PreArm"))][:8])
        if case.startswith("fence"):
            school = G.Polygon(SCHOOL)
            inside = np.array([school.contains(G.Point(*q)) for q in P[fly_]])
            seg = np.linalg.norm(np.diff(P[fly_], axis=0), axis=1)
            r["metres_in_school"] = round(float(seg[inside[1:] | inside[:-1]].sum()), 1)
            r["closest_to_school_m"] = round(float(min(school.distance(G.Point(*q))
                                                       for q in P[fly_])), 1)
            r["flight_s"] = round(float(T["t"][fly_][-1] - T["t"][fly_][0]), 1)
            r["path_m"] = round(float(seg.sum()), 1)
        else:
            dist = [min(math.dist(q, c) for c in POLES) - POLE_R for q in P]
            r["closest_to_pole_m"] = round(float(min(dist)), 2)
            r["widest_east_m"] = round(float(np.max(np.abs(P[:, 1]))), 1)
            t1, t2 = X.leave_and_arrive(T, (0, 0), end)
            r["leg_s"] = round(t2 - t1, 1) if t2 else None
            r["max_speed"] = round(float(np.max(np.hypot(T["vn"], T["ve"]))), 2)
            k = np.argmin(dist)
            r["speed_at_closest"] = round(float(np.hypot(T["vn"][k], T["ve"][k])), 2)
        print(r, flush=True)
        return r, P


REPEAT = ["poles_br5", "poles_br5_la10", "poles_br5_la10_m3", "poles_br5_la10_m5_fov120",
          "poles_br3"]
REP_KEYS = ("closest_to_pole_m", "widest_east_m", "speed_at_closest")


def main():
    path = OUT / "avoid.json"
    res = json.loads(path.read_text()) if path.exists() else {}
    npz = dict(np.load(OUT / "avoid.npz")) if (OUT / "avoid.npz").exists() else {}
    res["precheck"], extra = plans()
    npz.update(extra)
    if len(sys.argv) > 1 and sys.argv[1] == "repeat":
        rep = res.setdefault("repeats", {})
        for c in REPEAT:
            rep[c] = [{k: res[c][k] for k in REP_KEYS}] if c in res else []
            for seed in (2, 3):
                r, _ = fly(c, seed)
                rep[c].append({k: r[k] for k in REP_KEYS})
    elif not (len(sys.argv) > 1 and sys.argv[1] == "check"):
        cases = sys.argv[1:] or ["fence_plain", "fence_oa", "poles_plain", "poles_br5",
                                 "poles_br10", "poles_br3", "poles_br5_la10",
                                 "poles_br10_la10", "poles_br5_la10_m3",
                                 "poles_br5_la10_m5_fov120"]
        for c in cases:
            r, P = fly(c)
            res[c] = r
            npz[c] = P
    res["world"] = dict(school=SCHOOL, poles=POLES, pole_r=POLE_R, fov_deg=FOV,
                        range_m=RANGE)
    path.write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "avoid.npz", **npz)


if __name__ == "__main__":
    main()
