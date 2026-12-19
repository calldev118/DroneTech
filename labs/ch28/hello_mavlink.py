"""Section 28.3: a first pymavlink program.

Listens where a ground station listens, waits for an autopilot's heartbeat,
asks for GLOBAL_POSITION_INT twice a second and prints it.

    tools/sitl/venv/bin/python labs/ch28/hello_mavlink.py [url] [count]

url defaults to udpin:0.0.0.0:14550; count (default: for ever) stops after that
many positions. It sends no heartbeat of its own, so the drone does not count
it as a ground station (see the text).
"""
import os
import sys

os.environ["MAVLINK20"] = "1"              # before pymavlink is imported
from pymavlink import mavutil              # noqa: E402

url = sys.argv[1] if len(sys.argv) > 1 else "udpin:0.0.0.0:14550"
count = int(sys.argv[2]) if len(sys.argv) > 2 else None

MAV = mavutil.mavlink
m = mavutil.mavlink_connection(url,
                               source_system=255, source_component=190)
while True:                                # the first heartbeat from an autopilot
    hb = m.recv_match(type="HEARTBEAT", blocking=True)
    if hb.autopilot != MAV.MAV_AUTOPILOT_INVALID:
        break
sysid, compid = hb.get_srcSystem(), hb.get_srcComponent()
print("autopilot at", sysid, "/", compid)
m.mav.command_long_send(sysid, compid, MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 500_000,
                        0, 0, 0, 0, 0)     # every 500,000 us = 2 Hz
n = 0
while count is None or n < count:
    p = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
    if p.get_srcSystem() == sysid:
        print(f"{p.lat / 1e7:.7f} {p.lon / 1e7:.7f} {p.relative_alt / 1000:.1f} m")
        n += 1
