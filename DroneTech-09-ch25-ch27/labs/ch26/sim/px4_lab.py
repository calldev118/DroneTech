"""Labs 26.3 and 26.4 on PX4: RD-2's own driver and module flying in SIH.

    lidar        real time. Take off to 8 m, hover, then disturb RD-2's LiDAR line:
                 noise bytes (5 % of frames), a weak return (3 s) and a stuck reading
                 (2.0 m for 6 s); land. Shows rd2_tfmini coping and rd2_watch warning.
    stop<v>      5 x real time. Fly straight out at v m/s with no fence, switch the
                 470 m fence on at 300 m (R146) and see where RD-2 stops, against what
                 rd2_watch predicted (limit RD2_LIM_HOR 500 m). v = 5, 8, 10, 12.
    console      console outputs for Section 26.1 (uorb top, work_queue status, top).

    tools/sitl/venv/bin/python labs/ch26/sim/px4_lab.py lidar stop5 stop8 stop10 stop12
Writes results/px4_<scenario>.json and keeps each ULog in tools/sitl/run-ch26/logs.
"""
import json
import math
import shutil
import sys
import time

import sim26
from sim26 import S, MAV

RES = sim26.HERE.parent / "results"
LOGS = S.RUN / "logs"


def wait_until(sim, cond, wall):
    t0 = time.time()
    while time.time() - t0 < wall:
        sim.pump(0.1)
        if cond():
            return True
    return False


def keep_log(sim, name):
    LOGS.mkdir(parents=True, exist_ok=True)
    f = sim.log_file()
    if f is not None:
        shutil.copy(f, LOGS / f"px4_{name}.ulg")
    return LOGS / f"px4_{name}.ulg"


def lidar():
    sim = sim26.PX4Dev(speed=1, params=dict(MIS_TAKEOFF_ALT=8.0))
    events = []

    def mark(what):
        events.append((round(sim.t_now, 2), what))
        sim.texts.append((round(sim.t_now, 2), f"*** lab: {what} ***"))

    try:
        sim.start()
        sim.ready()
        sim.m.set_mode("TAKEOFF")
        t0 = time.time()
        while not getattr(sim, "armed", False) and time.time() - t0 < 60:
            sim.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            sim.pump(1.0)
        sim.command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
        wait_until(sim, lambda: sim.trace["alt"] and sim.trace["alt"][-1] > 7.6, 60)
        sim.m.set_mode("LOITER")
        sim.pump(8)
        mark("noise bytes in 5 % of frames")
        sim.pty.noise_p = 0.05
        sim.pump(8)
        sim.pty.noise_p = 0.0
        mark("noise off")
        sim.pump(3)
        mark("weak return (strength 40)")
        sim.pty.fault = "weak"
        sim.pump(3)
        sim.pty.fault = None
        mark("weak return over")
        sim.pump(3)
        mark("stuck at 2.0 m")
        sim.pty.fault = "stuck"
        sim.pump(6)
        sim.pty.fault = None
        mark("stuck over")
        sim.pump(4)
        status = {k: sim.console(f"{k} status", 1.0) for k in ("rd2_tfmini", "rd2_watch")}
        sim.command(MAV.MAV_CMD_NAV_LAND)
        wait_until(sim, sim.landed, 60)
        sim.pump(2)
        out = dict(events=events, texts=sim.texts, status=status,
                   pty_sent=sim.pty.sent, pty_inserted=sim.pty.inserted)
    finally:
        sim.stop()
    out["log"] = str(keep_log(sim, "lidar").relative_to(S.ROOT))
    return out


def stop(v):
    p = dict(MPC_XY_CRUISE=float(v), MPC_XY_VEL_MAX=max(12.0, float(v)),
             GF_MAX_HOR_DIST=0.0, RD2_LIM_HOR=500.0)
    sim = sim26.PX4Dev(speed=5, lidar=False, params=p)
    try:
        sim.start()
        sim.ready()
        lat, lon = S.offset(800.0, 0.0)
        items = []
        for seq, (cmd, la, lo, alt) in enumerate(
                [(MAV.MAV_CMD_NAV_TAKEOFF, S.HOME[0], S.HOME[1], 30.0),
                 (MAV.MAV_CMD_NAV_WAYPOINT, lat, lon, 30.0)]):
            items.append(sim.m.mav.mission_item_int_encode(
                sim.m.target_system, sim.m.target_component, seq,
                MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1, 0, 0, 0, 0,
                int(la * 1e7), int(lo * 1e7), alt, MAV.MAV_MISSION_TYPE_MISSION))
        sim.upload(items)
        sim.start_mission()
        fence_on = False
        t0 = time.time()
        while time.time() - t0 < 200:
            sim.pump(0.1)
            n = sim.trace["n"][-1] if sim.trace["n"] else 0.0
            if not fence_on and n > 300:
                sim.shell("param set GF_MAX_HOR_DIST 470")
                fence_on = True
                sim.texts.append((round(sim.t_now, 2), "*** lab: fence 470 m on ***"))
            if fence_on and sim.mode in ("RTL", "RETURN") and n < max(sim.trace["n"]) - 30:
                break
        tr = sim.trace
        out = dict(v=v, n_max=max(tr["n"]), texts=sim.texts,
                   t=tr["t"], n=tr["n"], mode=tr["mode"])
    finally:
        sim.stop()
    out["log"] = str(keep_log(sim, f"stop{v}").relative_to(S.ROOT))
    return out


def console():
    sim = sim26.PX4Dev(speed=1)
    try:
        sim.start()
        sim.ready()
        sim.pump(5)
        out = {c: sim.console(c, 2.5) for c in
               ("uorb top -1", "work_queue status", "rd2_watch status",
                "rd2_tfmini status", "listener rd2_watch")}
    finally:
        sim.stop()
    return out


def smoke():
    """The CI check (labs/ch26/ci/ci.sh): both modules start, read and publish."""
    import re
    sim = sim26.PX4Dev(speed=1)
    t0 = time.time()
    try:
        sim.start()
        sim.ready()
        sim.pump(3)
        tf = sim.console("rd2_tfmini status", 2.0)
        wt = sim.console("listener rd2_watch", 2.0)
    finally:
        sim.stop()
    good = re.search(r"frames good (\d+), checksum failures (\d+)", tf)
    checks = {"driver reads frames": bool(good) and int(good.group(1)) > 100,
              "no checksum failures": bool(good) and int(good.group(2)) == 0,
              "rd2_watch publishes": "TOPIC: rd2_watch" in wt and "margin" in wt}
    return dict(checks=checks, ok=all(checks.values()), seconds=time.time() - t0,
                driver=tf, watch=wt)


def main():
    RES.mkdir(exist_ok=True)
    for name in sys.argv[1:] or ["lidar", "stop5", "stop8", "stop10", "stop12", "console"]:
        if name == "lidar":
            out = lidar()
        elif name.startswith("stop"):
            out = stop(int(name[4:]))
        elif name == "smoke":
            out = smoke()
            print(json.dumps(out["checks"]))
            if not out["ok"]:
                (RES / "px4_smoke.json").write_text(json.dumps(out, indent=1))
                sys.exit(1)
        else:
            out = console()
        (RES / f"px4_{name}.json").write_text(json.dumps(out, indent=1, default=str))
        print(name, "done")


if __name__ == "__main__":
    main()
