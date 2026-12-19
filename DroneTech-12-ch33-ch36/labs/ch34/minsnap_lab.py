"""Lab 34.2: smooth trajectories, on paper and in ArduCopter SITL.

Six waypoints of an inspection route, 30 m up, turns of 45 to 135 degrees; RD-2's
limits are 10 m/s (WP_SPD) and 2.5 m/s^2 (WP_ACC, ArduCopter's default).

Part 1, on paper (no simulator):
    stop-and-go      straight legs, stop at every waypoint (trapezoidal speed)
    snap, plain      minimum snap through the six points, times in proportion to
                     leg length, stretched to the limits
    snap, timed      the same with points every 25 m and a search over the times
    snap, rounded    corners rounded 10 m (two points instead of one) and timed
    k = 2, 3, 4      minimum acceleration, jerk and snap on the same times

Part 2, RD-2 in ArduCopter 4.7.3 SITL (5 times real speed), the same six points:
    AUTO, waypoints  ArduPilot's own S-curve corners (MAV_CMD_NAV_WAYPOINT)
    AUTO, splines    MAV_CMD_NAV_SPLINE_WAYPOINT
    GUIDED, snap     "snap, rounded" streamed at 10 Hz as position, velocity and
                     acceleration targets (SET_POSITION_TARGET_LOCAL_NED)

    tools/sitl/venv/bin/python labs/ch34/minsnap_lab.py          # about 5 minutes
    tools/sitl/venv/bin/python labs/ch34/minsnap_lab.py paper    # part 1 only
Writes results/minsnap.json and results/minsnap.npz (Figure 34.6).
"""
import json
import sys
import time
from pathlib import Path

import numpy as np

import minsnap as M

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
WPS = np.array([(0, 0, 30), (120, 40, 30), (120, 180, 30), (20, 260, 30),
                (100, 340, 30), (200, 300, 30)], float)          # north, east, up (m)
V_LIM, A_LIM = 10.0, 2.5


def turn_angles(w):
    out = []
    for i in range(1, len(w) - 1):
        a, b = w[i, :2] - w[i - 1, :2], w[i + 1, :2] - w[i, :2]
        c = np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b)
        out.append(round(float(np.degrees(np.arccos(np.clip(c, -1, 1)))), 1))
    return out


def paper():
    res, arr = {}, {}
    legs = np.linalg.norm(np.diff(WPS[:, :2], axis=0), axis=1)
    res["route"] = dict(length_m=round(float(legs.sum()), 1), legs_m=np.round(legs, 1).tolist(),
                        turns_deg=turn_angles(WPS), cruise_only_s=round(legs.sum() / V_LIM, 1))
    res["stop_and_go_s"] = round(M.stop_and_go(WPS, V_LIM, A_LIM), 1)

    def row(tr, w=WPS):
        p = tr.peaks()
        return dict(duration_s=round(tr.duration, 1), pieces=len(tr.T),
                    v_peak=round(p["v"], 2), a_peak=round(p["a"], 2),
                    jerk_peak=round(p["jerk"], 2), tilt_deg=round(p["tilt_deg"], 1),
                    corner_miss_m=[round(x, 1) for x in M.corner_miss(tr, w)])
    t0 = time.time()
    plain = M.fit_limits(WPS, M.allocate(WPS), V_LIM, A_LIM)
    D0 = M.densify(WPS, 25)
    timed = M.optimise_times(D0, M.allocate_profile(D0, V_LIM, A_LIM), V_LIM, A_LIM, rounds=6)
    D1 = M.densify(M.round_corners(WPS, 10.0), 25)
    rounded = M.optimise_times(D1, M.allocate_profile(D1, V_LIM, A_LIM), V_LIM, A_LIM,
                               rounds=6)
    res["snap_plain"], res["snap_timed"], res["snap_rounded"] = (
        row(plain), row(timed), row(rounded))
    res["k_compare"] = {}
    for k, name in ((2, "acceleration"), (3, "jerk"), (4, "snap")):
        tr = M.Trajectory(WPS, plain.T, k)
        r = row(tr)
        t = np.arange(0, tr.duration, 0.02)
        j = tr.sample(t, 3)[:, :2]
        r["jerk_jump_max"] = round(float(np.max(np.linalg.norm(np.diff(j, axis=0), axis=1))), 3)
        res["k_compare"][name] = r
        arr[f"k{k}_pos"] = tr.sample(t)
        arr[f"k{k}_acc"] = tr.sample(t, 2)
    res["paper_seconds"] = round(time.time() - t0, 1)
    for name, tr in (("plain", plain), ("timed", timed), ("rounded", rounded)):
        t = np.arange(0, tr.duration, 0.05)
        arr[f"{name}_t"], arr[f"{name}_p"] = t, tr.sample(t)
        arr[f"{name}_v"], arr[f"{name}_a"] = tr.sample(t, 1), tr.sample(t, 2)
    return res, arr, rounded


def flights(traj):
    import sim34 as X
    out, arr = {}, {}
    start, end = WPS[0], WPS[-1]
    for name in ("auto_wp", "auto_spline", "guided_snap"):
        with X.rd2(f"ms-{name}", params=dict(WP_ACC=A_LIM)) as s:
            s.ready()
            if name.startswith("auto"):
                up = X.gcs.upload(s.link, X.mission(s.link, WPS[1:], 30.0,
                                                    spline=name == "auto_spline"))
                s.mode("GUIDED")
                s.arm()
                t_cmd = s.s["t"]
                s.mode("AUTO")
                s.command(X.MAV.MAV_CMD_MISSION_START, 0, 0)
                s.run_until(lambda st: np.hypot(st["n"] - end[0], st["e"] - end[1]) < 1.0,
                            300)
                s.run_for(5.0)
                plan = None
                ok = bool(up["ok"])
            else:
                s.takeoff(30.0)
                t_cmd = s.s["t"]
                last = [-1.0]
                t_go = s.s["t"]

                def step(t):
                    if t - last[0] >= 0.1:
                        last[0] = t
                        tt = min(t - t_go, traj.duration)
                        X.send_pva(s, *(traj.sample(tt, d)[0] for d in (0, 1, 2)))
                s.run_for(traj.duration + 8.0, step=step)
                plan = traj
                ok = True
            T = s.table(t_cmd)
            t0, t1 = X.leave_and_arrive(T, start, end)
            fly = (T["t"] >= t0) & (T["t"] <= (t1 or T["t"][-1]))
            P = np.c_[T["n"], T["e"]]
            miss = [float(np.min(np.linalg.norm(P[fly] - w[:2], axis=1))) for w in WPS[1:-1]]
            lean = float(np.max(np.hypot(T["roll"], T["pitch"])[fly]))
            sp = float(np.max(np.hypot(T["vn"], T["ve"])[fly]))
            r = dict(ok=ok, route_s=round(t1 - t0, 1) if t1 else None,
                     corner_miss_m=[round(x, 1) for x in miss], max_lean_deg=round(lean, 1),
                     max_speed=round(sp, 2),
                     mah=round(float(T["mah"][fly][-1] - T["mah"][fly][0]), 1),
                     alarms=[x for _, x in s.texts if "ailsafe" in x or "ence" in x])
            if plan is not None:
                tt = np.clip(T["t"][fly] - t_go, 0, plan.duration)
                ref = plan.sample(tt)[:, :2]
                err = np.linalg.norm(P[fly] - ref, axis=1)
                r["track_err_mean_m"] = round(float(err.mean()), 2)
                r["track_err_max_m"] = round(float(err.max()), 2)
            out[name] = r
            arr[f"{name}_ne"] = P[fly]
            print(name, r, flush=True)
    return out, arr


def main():
    res, arr, rounded = paper()
    print(json.dumps({k: v for k, v in res.items() if k != "k_compare"}, indent=1))
    if not (len(sys.argv) > 1 and sys.argv[1] == "paper"):
        f, a = flights(rounded)
        res["sitl"] = f
        arr.update(a)
    arr["wps"] = WPS
    (OUT / "minsnap.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "minsnap.npz", **arr)


if __name__ == "__main__":
    main()
