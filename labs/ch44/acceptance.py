"""Lab 44.2: capstone P4's acceptance tests, flown in ArduCopter 4.7.3 SITL.

P4 (autonomous GPS missions with failsafes) is accepted only when RD-2 does what its
design log says, on a real plan, with each fault put in on purpose. This lab is the
simulator half of that acceptance; the field half repeats it on the real drone.

    4.1  audit: the parameter file RD-2 flies (Chapter 25's decision table + Chapter 39's
         bench file, as labs/ch40/fly40.py loads them) against the values that the
         design-log rows name. Each expected value is found in its row's text.
    4.2  the survey plan through the pre-flight check (labs/ch34/rd2_precheck.py, R213)
    4.3  survey flown in Auto: every waypoint passed within 3 m, landed within 3 m of
         home (with 4.4 in the same flight: the GCS link silent for 10 s on line 2)
    4.5  radio lost (SIM_RC_FAIL 1) on reaching line 2's far end
    4.6  battery low (BATT_LOW_MAH raised past what is left) at the start of line 3,
         with SmartRTL (R211) and, to compare, with the file's RTL
    4.7  a plan that leaves a 150 m fence (the pre-flight check would stop it; flown as
         if it had been skipped)
    4.8  GNSS lost (SIM_GPS1_ENABLE 0) on line 2

The flights use RD-2 as Chapter 40 flies it (labs/ch40/fly40.py: quad X set explicitly,
a living IMU, 16 satellites, no wind), through Chapter 41's wrapper (labs/ch41/fly41.py),
which also records the simulator's TRUE height: after GNSS is lost the autopilot stops
sending its own position, so its last height would freeze on the plot. The two
corrections the audit asks for
(ECO_44 below) until they are folded into the decision table. Each simulator runs under
`nice -n 15` at 10 times real time in its own process group in tools/sitl/run-ch44;
only that group is stopped. Set DRONETECH_GUARD to a script that waits while the
computer is busy (fly40.guard).

    tools/sitl/venv/bin/python labs/ch44/acceptance.py            # everything
    tools/sitl/venv/bin/python labs/ch44/acceptance.py --audit    # 4.1 and 4.2 only

Writes results/acceptance.json and results/acceptance_series.npz.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
for p in ("ch40", "ch41", "ch34", "ch43"):
    sys.path.insert(0, str(ROOT / "labs" / p))
sys.dont_write_bytecode = True
import fly40                                   # noqa: E402  Chapter 40's RD-2 in SITL
import fly41                                   # noqa: E402  ... with the true height
import sim34                                   # noqa: E402  Chapter 34's mission items
import rd2_precheck as PRE                     # noqa: E402  the pre-flight check (R213)
import trace as T43                            # noqa: E402  Lab 43.1's design-log reader
S31 = fly40.S31
S31.RUN = ROOT / "tools" / "sitl" / "run-ch44"    # (fly41 had set run-ch41)
MAV, gcs = S31.MAV, S31.gcs
NAMES = {**S31.MODES, 21: "SMART_RTL"}

# What the design log says (parameter, value, row, words that must be in the row)
EXPECTED = [
    ("RC_FS_TIMEOUT", 0.3, 95, "RC_FS_TIMEOUT 0.3"),
    ("FS_THR_ENABLE", 1, 145, "radio 0.3 s → return (also in missions)"),
    ("FS_GCS_ENABLE", 1, 144, "`FS_GCS_ENABLE` 1"),
    ("FS_GCS_TIMEOUT", 5, 144, "`FS_GCS_TIMEOUT` 5"),
    ("FS_OPTIONS", 26, 278, "`FS_OPTIONS` 26"),
    ("BATT_FS_LOW_ACT", 3, 211, "`BATT_FS_LOW_ACT` 3"),
    ("BATT_FS_CRT_ACT", 1, 145, "land at 10 %"),
    ("BATT_LOW_MAH", 1680, 73, "BATT_LOW_MAH 20 %"),
    ("BATT_CRT_MAH", 840, 73, "BATT_CRT_MAH 10 %"),
    ("FENCE_RADIUS", 470, 146, "470 m radius"),
    ("FENCE_ALT_MAX", 115, 146, "115 m height"),
    ("FS_EKF_ACTION", 1, 128, "FS_EKF_ACTION 1"),
    ("FS_EKF_THRESH", 0.8, 128, "FS_EKF_THRESH 0.8"),
]
ECO_44 = dict(FS_OPTIONS=26, BATT_FS_LOW_ACT=3)       # what the audit finds missing

ALT = 30.0
# a small survey: three 120 m lines, 30 m apart, inside the 470 m fence
WPS = [(20, -40, ALT), (140, -40, ALT), (140, -10, ALT), (20, -10, ALT),
       (20, 20, ALT), (140, 20, ALT)]
WPS_FENCE = [(60, 0, ALT), (200, 0, ALT), (60, 0, ALT)]   # leaves a 150 m fence
SERIES = {}


def audit():
    keep, T43.UP_TO = T43.UP_TO, None              # read every row, R1 to the last
    log = {r["id"]: r for r in T43.read_log()}
    T43.UP_TO = keep
    params = fly40.Flight("audit", fast_log=False).params
    rows = []
    for name, want, rid, words in EXPECTED:
        row = log.get(rid)
        found = row is not None and words in (row["req"] + " " + row["why"])
        have = params.get(name)
        rows.append(dict(param=name, file=have, log=want, req=f"R{rid}",
                         in_row=found, ok=have is not None and
                         abs(float(have) - float(want)) < 1e-6))
    return rows


def plan_check(wps, fence_radius=470.0):
    route = ([(0.0, 0.0, ALT, PRE.TAKEOFF)] + [(n, e, a, PRE.WAYPOINT) for n, e, a in wps]
             + [(0.0, 0.0, None, PRE.RTL)])
    path = RES / f"plan_{len(wps)}wp_{int(fence_radius)}.plan"
    plan = PRE.write_plan(path, list(S31.HOME), route)
    res = PRE.check(plan, dict(fence_radius=fence_radius))
    return dict(plan=path.name, verdict=PRE.verdict(res), rules=res)


def modes_of(T):
    out = []
    for m in T["mode"][T["armed"] > 0]:
        nm = NAMES.get(int(m), str(int(m)))
        if not out or out[-1] != nm:
            out.append(nm)
    return out


def fly(name, params=None, wps=WPS, at=None, inject=None):
    """Arm in Guided, run the mission in Auto; when the drone's true position first
    comes within 3 m of waypoint `at` (index into wps), call inject(f)."""
    p = dict(ECO_44)
    p.update(params or {})
    f = fly41.Flight(name, params=p, fast_log=False)
    out = dict(name=name)
    try:
        f.start()
        f.ready()
        up = gcs.upload(f.link, sim34.mission(f.link, wps, ALT))
        f.mode("GUIDED")
        out["armed"] = f.arm()
        t0 = f.s["t"]
        f.mode("AUTO")
        f.command(MAV.MAV_CMD_MISSION_START, 0, 0)
        t_inj = None
        if at is not None:
            n, e, _ = wps[at]
            f.run_until(lambda s: math.hypot(s["n"] - n, s["e"] - e) < 3.0, 300)
            t_inj = f.s["t"]
            out["inject_at"] = [round(f.s["n"], 1), round(f.s["e"], 1),
                                round(-f.s["ed"], 1)]
            out["mah_at_inject"] = round(f.s["mah"], 0)
            inject(f)
        f.run_until(lambda s: not s["armed"], 700)
        f.run_for(1.0)
        T = f.table(t0)
        fly_ = T["armed"] > 0
        P = np.c_[T["n"], T["e"]]
        out.update(upload=bool(up["ok"]), finished=not f.s["armed"],
                   modes=modes_of(T),
                   wp_miss=[round(float(np.min(np.hypot(P[:, 0] - n, P[:, 1] - e))), 2)
                            for n, e, _ in wps],
                   land_from_home=round(math.hypot(f.s["n"], f.s["e"]), 2),
                   max_from_home=round(float(np.max(np.hypot(P[fly_, 0], P[fly_, 1]))), 1),
                   flight_s=round(float(T["t"][fly_][-1] - T["t"][fly_][0]), 1),
                   mah=round(float(T["mah"][fly_][-1]), 0),
                   texts=[f"{round(t - t0, 1)} s {x}" for t, x in f.texts
                          if t >= t0 and any(w in x for w in
                          ("ailsafe", "ence", "Battery", "EKF", "GPS", "Smart",
                           "Radio", "GCS", "Land", "RTL"))][:10])
        if t_inj is not None:
            A = f.table(t_inj)
            m0 = A["mode"][0]
            chg = np.nonzero(A["mode"] != m0)[0]
            out["mode_change_s"] = (round(float(A["t"][chg[0]] - t_inj), 2)
                                    if len(chg) else None)
            out["mode_after"] = (NAMES.get(int(A["mode"][chg[0]]), "?")
                                 if len(chg) else NAMES.get(int(m0), "?"))
            tr = np.array(f.truth)
            out["max_alt_after"] = round(float(np.max(tr[tr[:, 0] >= t_inj, 1])), 1)
            fl = A["armed"] > 0
            out["return_s"] = round(float(A["t"][fl][-1] - t_inj), 1)
            out["return_mah"] = round(float(A["mah"][fl][-1] - A["mah"][0]), 0)
            seg = np.hypot(np.diff(A["n"][fl]), np.diff(A["e"][fl]))
            out["return_path_m"] = round(float(seg.sum()), 1)
            out["drift_m"] = round(math.hypot(f.s["n"] - A["n"][0],
                                              f.s["e"] - A["e"][0]), 1)
            out["t_inject"] = round(t_inj - t0, 1)
        SERIES[name] = np.column_stack([T["t"] - t0, T["n"], T["e"], -T["ed"],
                                        T["mode"], T["armed"], T["mah"]])
        tr = np.array(f.truth)                     # (t, true height, sink rate)
        SERIES[name + "_truth"] = np.column_stack([tr[:, 0] - t0, tr[:, 1]])
    finally:
        f.stop()
    return out


# ------------------------------------------------------------------ the injections
def gcs_silent(f):
    """Our heartbeats stop for 10 s of simulated time, then come back (R144)."""
    beat = f.link.heartbeat
    f.link.heartbeat = lambda force=False: None
    f.run_for(10.0)
    f.link.heartbeat = beat


def radio_lost(f):
    f.set(SIM_RC_FAIL=1)                       # the receiver sends no pulses


def battery_low(f):
    """BATT_LOW_MAH raised to 100 mAh more than is left: the pack is 'low' from now
    on (after BATT_LOW_TIMER, 10 s by default)."""
    left = f.params["BATT_CAPACITY"] - f.s["mah"]
    f.set(BATT_LOW_MAH=int(left + 100))


def gnss_lost(f):
    f.set(SIM_GPS1_ENABLE=0)


def derived(F, series):
    """Numbers the chapter quotes, worked out from the flights (no new flying)."""
    def text_time(k, word):
        for x in F[k]["texts"]:
            if word in x:
                return float(x.split(" s ")[0])
        return None
    d = {}
    t = text_time("nominal", "GCS Failsafe -")
    d["gcs_fs_after_s"] = round(t - F["nominal"]["t_inject"], 1) if t else None
    d["gcs_mode_kept"] = F["nominal"]["mode_after"] == "AUTO"
    d["worst_wp_miss_m"] = max(F["nominal"]["wp_miss"])
    d["fence_overshoot_m"] = round(F["fence"]["max_from_home"] - 150.0, 1)
    s, r = F["batt_srtl"], F["batt_rtl"]
    d["batt"] = dict(path_ratio=round(s["return_path_m"] / r["return_path_m"], 1),
                     time_ratio=round(s["return_s"] / r["return_s"], 2),
                     mah_ratio=round(s["return_mah"] / r["return_mah"], 2),
                     extra_mah=s["return_mah"] - r["return_mah"],
                     extra_m=round(s["return_path_m"] - r["return_path_m"], 1),
                     mah_per_extra_m=round((s["return_mah"] - r["return_mah"]) /
                                           (s["return_path_m"] - r["return_path_m"]), 2))
    T = series["p4_gnss_lost"]
    t0 = F["gnss"]["t_inject"]
    land = S31.MODE_ID["LAND"]
    i = np.nonzero((T[:, 0] >= t0) & (T[:, 4] == land))[0][0]
    fl = np.nonzero(T[:, 5] > 0)[0][-1]
    loss = np.nonzero(T[:, 0] >= t0)[0][0]
    d["gnss"] = dict(to_land_s=F["gnss"]["mode_change_s"],
                     dead_reckoned_m=round(float(np.hypot(T[i, 1] - T[loss, 1],
                                                          T[i, 2] - T[loss, 2])), 1),
                     land_drift_m=round(float(np.hypot(T[fl, 1] - T[i, 1],
                                                       T[fl, 2] - T[i, 2])), 1),
                     from_loss_m=F["gnss"]["drift_m"],
                     max_true_alt_after=F["gnss"]["max_alt_after"])
    return d


def main():
    out = dict(audit=audit(), eco=ECO_44, plan=plan_check(WPS),
               plan_fence=plan_check(WPS_FENCE, 150.0))
    bad = [r["param"] for r in out["audit"] if not r["ok"]]
    print("audit differs:", bad, "rows found:",
          all(r["in_row"] for r in out["audit"]))
    print("plan:", out["plan"]["verdict"], "fence plan:", out["plan_fence"]["verdict"])
    if "--audit" not in sys.argv:
        out["flights"] = {
            "nominal": fly("p4_nominal", at=1, inject=gcs_silent),
            "rc": fly("p4_rc_lost", at=1, inject=radio_lost),
            "batt_srtl": fly("p4_batt_srtl", at=3, inject=battery_low),
            "batt_rtl": fly("p4_batt_rtl", dict(BATT_FS_LOW_ACT=2), at=3,
                            inject=battery_low),
            "fence": fly("p4_fence", dict(FENCE_RADIUS=150), wps=WPS_FENCE),
            "gnss": fly("p4_gnss_lost", at=1, inject=gnss_lost)}
        for k, r in out["flights"].items():
            print(k, json.dumps(r)[:900])
    elif (RES / "acceptance.json").exists():
        out["flights"] = json.loads((RES / "acceptance.json").read_text()).get("flights")
    if out.get("flights"):
        series = SERIES or dict(np.load(RES / "acceptance_series.npz"))
        out["derived"] = derived(out["flights"], series)
        print("derived", out["derived"])
    RES.mkdir(exist_ok=True)
    (RES / "acceptance.json").write_text(json.dumps(out, indent=1))
    if SERIES:
        np.savez_compressed(RES / "acceptance_series.npz", **SERIES)


if __name__ == "__main__":
    main()
