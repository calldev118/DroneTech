"""Lab 30.3 (ArduPilot part): the same "companion stops" test on ArduCopter 4.7.3, RD-2's own autopilot.

    tools/sitl/venv/bin/python labs/ch30/guided_lab.py        # about 2 min

A companion that talks MAVLink (as MAVROS or our own program would) flies RD-2 in Guided
mode by velocity targets (SET_POSITION_TARGET_LOCAL_NED, velocity only) at 10 Hz: 3 m/s
east for 5 s, then it stops sending. ArduCopter's GUID_TIMEOUT (default 3 s,
ArduCopter/Parameters.cpp) decides when the drone stops by itself. Run twice: with the
default and with GUID_TIMEOUT 0.5 s. A third run sends a *position* target 40 m east
once and goes silent: GUID_TIMEOUT does not apply to position targets, so the drone
keeps going to the point. Writes results/guided.json.
"""
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch28"))
import gcs                                      # noqa: E402
import sim28                                    # noqa: E402
from pymavlink import mavutil                   # noqa: E402

MAV = mavutil.mavlink
RES = HERE / "results"
PORT = 14670
VEL_ONLY = 0b0000_1101_1100_0111                # ignore position, acceleration, yaw rate
POS_ONLY = 0b0000_1101_1111_1000                # ignore velocity, acceleration, yaw rate


def state(link):
    m = link.recv("LOCAL_POSITION_NED", 1.0)
    return m


def fly_and_stop(link, guid_timeout, pos_target=False):
    """Climb to 5 m in Guided, then 3 m/s east for 5 s (or one position target), then silence."""
    link.mav.param_set_send(link.tsys, link.tcomp, b"GUID_TIMEOUT", guid_timeout,
                            MAV.MAV_PARAM_TYPE_REAL32)
    link.idle(1.0)
    link.mav.set_mode_send(link.tsys, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)   # GUIDED
    link.idle(1.0)
    arm = gcs.command(link, MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    tko = gcs.command(link, MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5)
    t0 = time.time()
    while time.time() - t0 < 30:
        m = state(link)
        if m and m.z < -4.8:
            break
    link.idle(3.0)
    trace, t_stop = [], None
    t_start = time.time()
    m = state(link)
    start = (m.x, m.y)
    if pos_target:
        link.mav.set_position_target_local_ned_send(
            0, link.tsys, link.tcomp, MAV.MAV_FRAME_LOCAL_NED, POS_ONLY,
            start[0], start[1] + 40.0, -5.0, 0, 0, 0, 0, 0, 0, 0, 0)
        t_stop = time.time()
    while time.time() - t_start < 22:
        t = time.time() - t_start
        if not pos_target and t < 5.0:
            link.mav.set_position_target_local_ned_send(
                0, link.tsys, link.tcomp, MAV.MAV_FRAME_LOCAL_NED, VEL_ONLY,
                0, 0, 0, 0.0, 3.0, 0.0, 0, 0, 0, 0, 0)
        elif t_stop is None:
            t_stop = time.time()
        m = link.recv("LOCAL_POSITION_NED", 0.1)
        if m:
            trace.append((round(time.time() - t_start, 3), m.x - start[0], m.y - start[1],
                          m.vx, m.vy))
    ts = t_stop - t_start
    after = [r for r in trace if r[0] >= ts]
    # time at which the speed first falls below 2.5 m/s after the last message
    slow = next((r for r in after if math.hypot(r[3], r[4]) < 2.5), None)
    still = next((r for r in after if math.hypot(r[3], r[4]) < 0.2), after[-1])
    out = {"guid_timeout": guid_timeout, "position_target": pos_target,
           "arm": arm["name"], "takeoff": tko["name"],
           "last_message_s": round(ts, 2), "final_east_m": round(trace[-1][2], 2)}
    if pos_target:                  # the one message was the target: how long to get there
        there = next((r for r in trace if abs(r[2] - 40.0) < 0.5), None)
        out["reached_40m_after_s"] = round(there[0] - ts, 2) if there else None
    else:
        out.update(braking_starts_after_s=round(slow[0] - ts, 2) if slow else None,
                   stopped_after_s=round(still[0] - ts, 2),
                   east_travel_after_last_message_m=round(still[2] - after[0][2], 2))
    # land and disarm before the next run
    link.mav.set_mode_send(link.tsys, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)   # LAND
    t0 = time.time()
    while time.time() - t0 < 40:
        hb = link.recv("HEARTBEAT", 1.0)
        if hb and not hb.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED:
            break
    link.idle(2.0)
    return out, trace


def main():
    RES.mkdir(exist_ok=True)
    sim28.RUN = ROOT / "tools" / "sitl" / "run-ch30"
    proc = sim28.ap_start(port=PORT)
    out = {"version": "ArduCopter 4.7.3 SITL, RD-2 parameters (Chapter 25)", "runs": []}
    traces = {}
    try:
        link = gcs.Link(f"udpin:127.0.0.1:{PORT}")
        link.wait_vehicle(90)
        gcs.set_interval(link, MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 10)
        t0 = time.time()                                   # wait for the EKF to use GPS
        while time.time() - t0 < 90:
            m = link.recv("EKF_STATUS_REPORT", 1.0)
            if m and m.flags & 0x10 and time.time() - t0 > 20:   # EKF_POS_HORIZ_ABS
                break
        for gt, pos in ((3.0, False), (0.5, False), (3.0, True)):
            r, tr = fly_and_stop(link, gt, pos)
            out["runs"].append(r)
            traces[f"t{gt}_{'pos' if pos else 'vel'}"] = tr
            print(r)
    finally:
        sim28.stop(proc)
    (RES / "guided.json").write_text(json.dumps(out | {"traces": traces}, indent=1))


if __name__ == "__main__":
    main()
