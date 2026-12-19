"""fly_mission.py - upload a waypoint mission to a simulated drone, fly it and log the flight.

Lab 3.1 (Chapter 3). Works with ArduPilot SITL and PX4 SITL.

  ArduPilot:  python3 fly_mission.py --connect tcp:127.0.0.1:5762
  PX4:        python3 fly_mission.py --connect udpin:0.0.0.0:14540

The mission: take off to 20 m, fly a 100 m x 50 m rectangle (north, west, south),
then return to launch and land. Every position report is written to flight_log.csv.
Needs pymavlink:  pip install pymavlink
"""
import argparse
import csv
import math
import time

from pymavlink import mavutil

ALT_M = 20.0
UNSET = 2**31 - 1                              # INT32_MAX: "no value" in MISSION_ITEM_INT
LEGS_NE_M = [(100, 0), (100, -50), (0, -50)]   # corners: metres north and east of home (negative east = west)


def offset(lat, lon, north_m, east_m):
    """Latitude and longitude a few hundred metres from (lat, lon), flat-Earth approximation."""
    r_earth = 6378137.0
    dlat = north_m / r_earth
    dlon = east_m / (r_earth * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def wait_autopilot(m, timeout_s=60):
    """Wait for a heartbeat from the drone itself (ground stations send heartbeats too)."""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
        if hb and hb.type != mavutil.mavlink.MAV_TYPE_GCS and \
                hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            return hb
    raise RuntimeError("no autopilot heartbeat: is the simulator running?")


def wait_position(m):
    """Wait until the autopilot reports a valid GPS position; return home lat, lon."""
    while True:
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        if msg and msg.lat != 0:
            return msg.lat / 1e7, msg.lon / 1e7


def mission_items(m, home_lat, home_lon, ardupilot):
    """Build the list of MISSION_ITEM_INT messages."""
    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    cmds = []
    if ardupilot:                                  # ArduPilot keeps item 0 for home
        cmds.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, home_lat, home_lon, 0))
    cmds.append((mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, home_lat, home_lon, ALT_M))
    for n, e in LEGS_NE_M:
        lat, lon = offset(home_lat, home_lon, n, e)
        cmds.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, lat, lon, ALT_M))
    cmds.append((mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, None, None, 0))
    items = []
    for seq, (cmd, lat, lon, alt) in enumerate(cmds):
        # MAVLink rule: an unused latitude/longitude is INT32_MAX, not 0 (PX4 checks this)
        x = UNSET if lat is None else int(lat * 1e7)
        y = UNSET if lon is None else int(lon * 1e7)
        # an item with no position (RTL) uses the MISSION frame, the rest are relative to home
        item_frame = mavutil.mavlink.MAV_FRAME_MISSION if lat is None else frame
        items.append(m.mav.mission_item_int_encode(
            m.target_system, m.target_component, seq, item_frame, cmd,
            0, 1, 0, 0, 0, 0, x, y, alt,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION))
    return items


def upload(m, items):
    """The MAVLink mission protocol: send the count, then answer each request with one item."""
    m.mav.mission_count_send(m.target_system, m.target_component, len(items),
                             mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    while True:
        msg = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                           blocking=True, timeout=10)
        if msg is None:
            raise RuntimeError("no reply from the autopilot during mission upload")
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"mission rejected, code {msg.type}")
            return
        m.mav.send(items[msg.seq])


def set_interval(m, msg_id, hz):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                            msg_id, 1e6 / hz, 0, 0, 0, 0, 0)


def arm(m, timeout_s=300):
    """Keep asking to arm until the pre-arm checks pass (GPS and EKF need time to settle).

    A freshly started simulator needs one to two minutes. While it waits, the script
    prints each new reason the autopilot gives for refusing, e.g. "Need Position Estimate".
    """
    t0, seen, next_try = time.time(), set(), 0.0
    while time.time() - t0 < timeout_s:
        if time.time() >= next_try:
            m.mav.command_long_send(m.target_system, m.target_component,
                                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            next_try = time.time() + 3
        msg = m.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            text = msg.text.strip()
            if text not in seen and any(w in text.lower() for w in ("arm", "preflight")):
                seen.add(text)
                print(f"  waiting ({time.time() - t0:4.0f} s): {text}")
        elif msg.get_srcSystem() == m.target_system and \
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            return
    raise RuntimeError("could not arm: check the pre-arm messages in your ground station")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", default="tcp:127.0.0.1:5762")
    ap.add_argument("--log", default="flight_log.csv")
    args = ap.parse_args()

    m = mavutil.mavlink_connection(args.connect, source_system=250)
    hb = wait_autopilot(m)
    ardupilot = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
    print(f"connected: system {m.target_system}, {'ArduPilot' if ardupilot else 'PX4'}")

    set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10)
    set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, 2)
    home_lat, home_lon = wait_position(m)
    print(f"home: {home_lat:.6f}, {home_lon:.6f}")

    upload(m, mission_items(m, home_lat, home_lon, ardupilot))
    print("mission uploaded")

    if ardupilot:
        m.set_mode("GUIDED")
        arm(m)
        m.set_mode("AUTO")
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0, 0, 0, 0, 0, 0, 0)
    else:
        m.set_mode("MISSION")
        arm(m)
    print("armed, mission started")

    t0 = time.time()
    seq = 0
    armed_seen = False
    with open(args.log, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "north_m", "east_m", "alt_m", "speed_ms", "wp"])
        while time.time() - t0 < 600:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_CURRENT", "HEARTBEAT",
                                     "STATUSTEXT"], blocking=True, timeout=5)
            if msg is None:
                continue
            kind = msg.get_type()
            if kind == "MISSION_CURRENT":
                seq = msg.seq
            elif kind == "STATUSTEXT":
                print(f"  [{time.time() - t0:5.1f} s] {msg.text}")
            elif kind == "HEARTBEAT" and msg.get_srcSystem() == m.target_system:
                armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                armed_seen |= armed
                if armed_seen and not armed:
                    print(f"landed and disarmed after {time.time() - t0:.1f} s")
                    break
            elif kind == "GLOBAL_POSITION_INT":
                north = math.radians(msg.lat / 1e7 - home_lat) * 6378137.0
                east = math.radians(msg.lon / 1e7 - home_lon) * 6378137.0 * math.cos(math.radians(home_lat))
                speed = math.hypot(msg.vx, msg.vy) / 100
                w.writerow([f"{time.time() - t0:.2f}", f"{north:.2f}", f"{east:.2f}",
                            f"{msg.relative_alt / 1000:.2f}", f"{speed:.2f}", seq])
    print("log written:", args.log)


if __name__ == "__main__":
    main()
