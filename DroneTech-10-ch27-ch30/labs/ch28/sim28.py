"""Start RD-2 in ArduCopter 4.7 SITL (and PX4 v1.18 SIH) for the Chapter 28 labs.

Builds on Chapter 25's set-up (labs/ch25/sitl/sitl.py): the same RD-2 frame file,
the same parameter table, the same Delhi home. What is new here:

    * SERIAL0 is a UDP client (`--serial0 udpclient:127.0.0.1:PORT`), so the
      drone talks to whatever listens on PORT: a ground station, Lab 28.2's
      simulated radio or Lab 28.3's router;
    * several drones can run at once: instance N (`-I N`) moves the simulator's
      own TCP ports by 10 N, and `--sysid` gives each drone its own MAV_SYSID;
    * each drone has its own folder, tools/sitl/run-ch28/apN.

Every simulator runs under `nice -n 15` in its own process group, and only that
group is stopped.
"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch25" / "sitl"))
sys.path.insert(0, str(ROOT / "labs" / "ch23" / "sitl"))
import sitl as S25                     # noqa: E402  (Chapter 25: HOME, PX4 SIH settings)

AP_BIN = S25.AP_DIR / "build" / "sitl" / "bin" / "arducopter"
RUN = ROOT / "tools" / "sitl" / "run-ch28"
HOME = S25.HOME


def ap_start(instance=0, sysid=1, port=14660, speedup=1, params=None, home=HOME,
             log=True):
    """ArduCopter SITL as RD-2; MAVLink on UDP to 127.0.0.1:port. Returns the process."""
    import autotune_sitl as AT                           # Chapter 23's RD-2 frame file
    run = RUN / f"ap{instance}"
    (run / "logs").mkdir(parents=True, exist_ok=True)
    for f in (run / "logs").glob("*.BIN"):
        f.unlink()
    (run / "rd2_sitl.json").write_text(json.dumps(AT.frame_json(), indent=1))
    p = dict(S25.CFG.ap_params(sitl_only=True))
    p.update(SIM_BATT_VOLTAGE=16.8, LOG_DISARMED=0, BATT_MONITOR=4)
    p.update(params or {})
    (run / "rd2.parm").write_text("".join(f"{k} {v}\n" for k, v in p.items()))
    defaults = f"{S25.AP_DIR / 'Tools/autotest/default_params/copter.parm'},rd2.parm"
    cmd = ["nice", "-n", "15", str(AP_BIN), "--model", "x:rd2_sitl.json",
           "--speedup", str(speedup), "-I", str(instance), "--sysid", str(sysid), "-w",
           "--defaults", defaults, "--home", f"{home[0]},{home[1]},{home[2]},0",
           "--serial0", f"udpclient:127.0.0.1:{port}"]
    out = open(run / "sitl.log", "w") if log else subprocess.DEVNULL
    return subprocess.Popen(cmd, cwd=run, stdout=out, stderr=subprocess.STDOUT,
                            start_new_session=True)


def px4_start(speedup=1):
    """PX4 v1.18 SIH as RD-2 (Chapter 25's settings). MAVLink: its offboard link,
    sending to UDP 14540 and listening on 14580. Returns (process, shell)."""
    run = RUN / "px4"
    run.mkdir(parents=True, exist_ok=True)
    for f in ("parameters.bson", "parameters_backup.bson", "dataman"):
        (run / f).unlink(missing_ok=True)
    env = dict(os.environ, PX4_SIM_MODEL="sihsim_quadx", PX4_SIMULATOR="sihsim",
               PX4_SIM_SPEED_FACTOR=str(speedup), PX4_HOME_LAT=str(HOME[0]),
               PX4_HOME_LON=str(HOME[1]), PX4_HOME_ALT=str(HOME[2]))
    proc = subprocess.Popen(
        ["nice", "-n", "15", str(S25.PX4_BUILD / "bin" / "px4"), str(S25.PX4_BUILD / "etc"),
         "-s", "etc/init.d-posix/rcS", "-w", str(run)],
        stdin=subprocess.PIPE, stdout=open(run / "px4.log", "w"), stderr=subprocess.STDOUT,
        env=env, start_new_session=True)

    def shell(line):
        proc.stdin.write((line + "\n").encode())
        proc.stdin.flush()
    return proc, shell


def px4_configure(shell):
    """RD-2's numbers in SIH and its parameter table (as Lab 25.1)."""
    p = dict(S25.SIH_RD2)
    p.update(S25.PX4_GEOMETRY)
    p.update(S25.CFG.px4_params(sitl_only=True))
    p.update(MPC_THR_HOVER=0.47)
    for k, v in p.items():
        shell(f"param set {k} {v}")
    time.sleep(1.0)


def stop(proc):
    """Stop one simulator: its own process group only."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, 15)
        proc.wait(timeout=20)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(proc.pid, 9)
        except ProcessLookupError:
            pass


def survey(alt=30.0, lanes=4, length=120.0, spacing=30.0, home=HOME):
    """RD-2's survey as (command, lat, lon, alt): take-off, lawnmower lanes, RTL.
    ArduPilot's item 0 is home; it is sent like any other item."""
    from pymavlink import mavutil
    MAV = mavutil.mavlink
    out = [(MAV.MAV_CMD_NAV_WAYPOINT, home[0], home[1], 0.0),
           (MAV.MAV_CMD_NAV_TAKEOFF, home[0], home[1], alt)]
    for k in range(lanes):
        e = k * spacing
        ns = (0.0, length) if k % 2 == 0 else (length, 0.0)
        for n in ns:
            lat, lon = S25.offset(n + 20.0, e + 20.0, home)
            out.append((MAV.MAV_CMD_NAV_WAYPOINT, lat, lon, alt))
    out.append((MAV.MAV_CMD_NAV_RETURN_TO_LAUNCH, None, None, 0.0))
    return out


def items_int(mav, tsys, tcomp, cmds, mission_type=0, ardupilot=True):
    """MISSION_ITEM_INT messages from (command, lat, lon, alt) tuples."""
    from pymavlink import mavutil
    MAV = mavutil.mavlink
    if not ardupilot:
        cmds = cmds[1:]                                   # PX4 has no home item
    out = []
    for seq, (cmd, lat, lon, alt) in enumerate(cmds):
        x = 2 ** 31 - 1 if lat is None else int(round(lat * 1e7))
        y = 2 ** 31 - 1 if lon is None else int(round(lon * 1e7))
        frame = MAV.MAV_FRAME_MISSION if lat is None else \
            MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        out.append(mav.mission_item_int_encode(tsys, tcomp, seq, frame, cmd, 0, 1,
                                               0, 0, 0, 0, x, y, alt, mission_type))
    return out
