"""Lab 28.5: RD-2's survey as files that ground stations open (Section 28.5).

    results/rd2_survey.plan        QGroundControl's JSON plan: mission, geofence, rally
    results/rd2_survey.waypoints   the plain-text "QGC WPL 110" format (Mission Planner,
                                   MAVProxy, QGC all read it)

The .plan follows the field layout of the example in QGroundControl's developer
guide ("Plan File Format"); it is checked here by reading it back, and it
should be opened once in QGroundControl on your own computer. The .waypoints file
is checked with a real tool: MAVProxy 1.8.75 loads it into ArduCopter SITL with
"wp load", and the lab reads the drone's mission back over MAVLink and compares.

    tools/sitl/venv/bin/python labs/ch28/plans.py            # about 1 min
"""
import json
import os
import re
from types import SimpleNamespace
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gcs                       # noqa: E402
import sim28                     # noqa: E402
from pymavlink import mavutil, mavwp   # noqa: E402

MAV = mavutil.mavlink
RES = HERE / "results"
FENCE_RADIUS = 470.0             # R146
NAN = float("nan")


def rows():
    """The survey as (frame, command, params[7]) rows; ArduPilot's item 0 is home."""
    out = []
    for cmd, lat, lon, alt in sim28.survey():
        if lat is None:                                   # RTL: no position
            out.append((MAV.MAV_FRAME_MISSION, cmd, [0, 0, 0, 0, 0, 0, 0]))
        else:
            if not out:                                   # home: above sea level
                out.append((MAV.MAV_FRAME_GLOBAL, cmd, [0, 0, 0, 0, lat, lon, sim28.HOME[2]]))
            else:
                out.append((MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT, cmd, [0, 0, 0, 0, lat, lon, alt]))
    return out


def write_waypoints(path):
    """QGC WPL 110: INDEX CURRENT FRAME COMMAND P1..P4 LAT LON ALT AUTOCONTINUE, tabs.
    Latitude and longitude with 8 decimals (pymavlink's own writer uses %f: 6
    decimals, which rounds positions to about 0.11 m)."""
    lines = ["QGC WPL 110"]
    for i, (frame, cmd, p) in enumerate(rows()):
        cur = 1 if i == 0 else 0
        lines.append("\t".join([str(i), str(cur), str(frame), str(cmd)] +
                               [f"{v:.6f}" for v in p[:4]] +
                               [f"{p[4]:.8f}", f"{p[5]:.8f}", f"{p[6]:.6f}", "1"]))
    Path(path).write_text("\n".join(lines) + "\n")


def write_plan(path, firmware=MAV.MAV_AUTOPILOT_ARDUPILOTMEGA):
    """QGroundControl .plan (JSON). Home is not an item: plannedHomePosition."""
    home = sim28.HOME
    items = []
    for i, (frame, cmd, p) in enumerate(rows()[1:]):
        params = list(p)
        if cmd == MAV.MAV_CMD_NAV_TAKEOFF or cmd == MAV.MAV_CMD_NAV_WAYPOINT:
            params[3] = None                              # yaw: "no change" (NaN)
        items.append({"AMSLAltAboveTerrain": None, "Altitude": p[6], "AltitudeMode": 0,
                      "autoContinue": True, "command": cmd, "doJumpId": i + 1,
                      "frame": frame, "params": params, "type": "SimpleItem"})
    lat, lon = home[0] + 0.0005, home[1]                  # rally point 55 m north
    plan = {
        "fileType": "Plan", "version": 1, "groundStation": "RD-2 book lab (plans.py)",
        "mission": {"cruiseSpeed": 8, "firmwareType": firmware, "globalPlanAltitudeMode": 1,
                    "hoverSpeed": 5, "items": items,
                    "plannedHomePosition": [home[0], home[1], home[2]],
                    "vehicleType": MAV.MAV_TYPE_QUADROTOR, "version": 2},
        "geoFence": {"circles": [{"circle": {"center": [home[0], home[1]],
                                             "radius": FENCE_RADIUS},
                                  "inclusion": True, "version": 1}],
                     "polygons": [], "version": 2},
        "rallyPoints": {"points": [{"coordinate": [lat, lon, 30.0], "frame": 3}],
                        "version": 3},
    }
    Path(path).write_text(json.dumps(plan, indent=4))
    return plan


def read_plan(path):
    """Back from the .plan to rows, as a ground station would before uploading."""
    plan = json.loads(Path(path).read_text())
    m = plan["mission"]
    home = m["plannedHomePosition"]
    out = [(MAV.MAV_FRAME_GLOBAL, MAV.MAV_CMD_NAV_WAYPOINT, [0, 0, 0, 0] + home)]
    for it in m["items"]:
        p = [0.0 if v is None else v for v in it["params"]]
        out.append((it["frame"], it["command"], p))
    return out, plan["geoFence"], plan["rallyPoints"]


def as_int(m, convert=int):
    """A file item (degrees) as the MISSION_ITEM_INT that carries it (1e-7 degrees).
    MAVProxy converts with int(), which cuts off the fraction instead of rounding."""
    d = {k: getattr(m, k) for k in ("seq", "frame", "command", "param1", "param2", "param3",
                                    "param4", "z", "autocontinue", "mission_type")}
    return SimpleNamespace(**d, x=convert(m.x * 1e7), y=convert(m.y * 1e7))


def through_mavproxy(wp_file):
    """MAVProxy loads the file into SITL ("wp load"); we read the mission back."""
    drone_port, out_port = 14780, 14781
    proc = sim28.ap_start(port=drone_port)
    run = sim28.RUN / "mavproxy-plans"
    run.mkdir(parents=True, exist_ok=True)
    mp = None
    try:
        time.sleep(12)                                    # let the mission library start
        exe = Path(sys.executable).with_name("mavproxy.py")
        # typed at MAVProxy's prompt once it has seen the drone (as "--cmd" the load
        # ran before the first heartbeat and nothing was sent)
        mp = subprocess.Popen(
            ["nice", "-n", "15", sys.executable, str(exe),
             f"--master=udpin:127.0.0.1:{drone_port}", f"--out=udp:127.0.0.1:{out_port}",
             "--source-system=250", "--no-state", "--streamrate=-1"],
            cwd=run, stdin=subprocess.PIPE, stdout=open(run / "mavproxy.log", "w"),
            stderr=subprocess.STDOUT, start_new_session=True, text=True)
        time.sleep(6)
        mp.stdin.write(f"wp load {wp_file}\n")
        mp.stdin.flush()
        time.sleep(8)
        link = gcs.Link(f"udpin:127.0.0.1:{out_port}", sysid=254)
        link.wait_vehicle(30)
        back, st = gcs.download(link)
        link.m.close()
        log = (run / "mavproxy.log").read_text(errors="replace")
        said = [re.sub(r"\S*/(?=[^/\s]+\.waypoints)", "", ln.strip())      # no local paths
                for ln in log.splitlines() if "aypoint" in ln]
        return back, st, said[:6]
    finally:
        if mp is not None:
            sim28.stop(mp)
        sim28.stop(proc)


def main():
    RES.mkdir(exist_ok=True)
    wp_file, plan_file = RES / "rd2_survey.waypoints", RES / "rd2_survey.plan"
    write_waypoints(wp_file)
    write_plan(plan_file)
    src = rows()
    out = dict(items=len(src), waypoints_bytes=wp_file.stat().st_size,
               plan_bytes=plan_file.stat().st_size)
    # 1. pymavlink's loader (the one MAVProxy uses) reads our file
    loader = mavwp.MAVWPLoader()
    out["pymavlink_loaded"] = loader.load(str(wp_file))
    # 2. the .plan read back gives the same rows
    back_rows, fence, rally = read_plan(plan_file)
    same = len(back_rows) == len(src) and all(
        a[0] == b[0] and a[1] == b[1] and all(abs(x - y) < 1e-9 for x, y in zip(a[2], b[2]))
        for a, b in zip(src, back_rows))
    out["plan_roundtrip"] = same
    out["fence_radius"] = fence["circles"][0]["circle"]["radius"]
    out["rally_points"] = len(rally["points"])
    # 3. a real tool: MAVProxy uploads the file, the drone holds it, we read it back
    back, st, said = through_mavproxy(wp_file)
    out["mavproxy_said"] = said
    out["drone_items"] = None if back is None else len(back)
    if back is not None:
        sent = [as_int(m) for m in loader.wpoints]
        real, raw = gcs.compare(sent, back)
        out["drone_same"] = not real
        out["drone_real_diffs"] = real[:5]
        out["drone_raw_diffs"] = raw
        exact = [as_int(m, round) for m in loader.wpoints]
        err = [abs(a.x - b.x) for a, b in zip(exact[1:], back[1:]) if b.x] + \
              [abs(a.y - b.y) for a, b in zip(exact[1:], back[1:]) if b.y]
        out["truncation_1e7deg"] = max(err) if err else None
    (RES / "plans.json").write_text(json.dumps(out, indent=1, default=str))
    print(json.dumps(out, default=str))


if __name__ == "__main__":
    main()
