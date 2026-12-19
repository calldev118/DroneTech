"""Record attitude, position and battery data from a SITL flight (Chapter 4).

Start ArduPilot SITL (Chapter 3), then in a second terminal:
    python3 record_attitude.py --connect tcp:127.0.0.1:5763 --out run1
and in a third terminal fly the Lab 3.1 mission:
    python3 ../../ch03/sitl/fly_mission.py
The recorder stops by itself when the drone disarms after the flight.

It writes three CSV files into the --out folder:
  attitude.csv   t_s, roll/pitch/yaw (rad, the autopilot's Euler angles),
                 p/q/r (body rates, rad/s), qw/qx/qy/qz (its quaternion)
  position.csv   t_s, LOCAL_POSITION_NED x/y/z/vx/vy/vz, and lat/lon/alt
  battery.csv    t_s, voltage_V, current_A, consumed_mAh
plus origin.txt, the EKF origin that LOCAL_POSITION_NED is measured from.
"""
import argparse
import csv
import os
import time

from pymavlink import mavutil

RATES_HZ = {30: 25,    # ATTITUDE
            31: 25,    # ATTITUDE_QUATERNION
            32: 10,    # LOCAL_POSITION_NED
            33: 10,    # GLOBAL_POSITION_INT
            1: 5,      # SYS_STATUS (battery current)
            147: 2}    # BATTERY_STATUS (mAh used)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", default="tcp:127.0.0.1:5763")
    ap.add_argument("--out", default="run1")
    ap.add_argument("--timeout", type=float, default=600)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    m = mavutil.mavlink_connection(a.connect)
    m.wait_heartbeat()
    print(f"connected to system {m.target_system}")
    for msg_id, hz in RATES_HZ.items():
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                0, msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                            0, 49, 0, 0, 0, 0, 0, 0)   # GPS_GLOBAL_ORIGIN

    att, quat, pos, glob, bat = {}, {}, {}, {}, []
    current_A, consumed, last_tb = None, None, 0
    armed_seen, start = False, time.time()
    while time.time() - start < a.timeout:
        msg = m.recv_match(blocking=True, timeout=1)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "ATTITUDE":
            last_tb = msg.time_boot_ms                     # time base for SYS_STATUS
            att[msg.time_boot_ms] = (msg.roll, msg.pitch, msg.yaw,
                                     msg.rollspeed, msg.pitchspeed,
                                     msg.yawspeed)
        elif t == "ATTITUDE_QUATERNION":
            quat[msg.time_boot_ms] = (msg.q1, msg.q2, msg.q3, msg.q4)
        elif t == "LOCAL_POSITION_NED":
            pos[msg.time_boot_ms] = (msg.x, msg.y, msg.z,
                                     msg.vx, msg.vy, msg.vz)
        elif t == "GLOBAL_POSITION_INT":
            glob[msg.time_boot_ms] = (msg.lat / 1e7, msg.lon / 1e7,
                                      msg.alt / 1000)
        elif t == "SYS_STATUS":
            current_A = msg.current_battery / 100          # 10 mA units
            volt = msg.voltage_battery / 1000
            bat.append((last_tb / 1000, volt, current_A, consumed))
        elif t == "BATTERY_STATUS":
            consumed = msg.current_consumed                # mAh
        elif t == "GPS_GLOBAL_ORIGIN":
            with open(os.path.join(a.out, "origin.txt"), "w") as f:
                f.write(f"{msg.latitude / 1e7:.7f},{msg.longitude / 1e7:.7f},"
                        f"{msg.altitude / 1000:.3f}\n")
            print("origin", msg.latitude / 1e7, msg.longitude / 1e7)
        elif t == "HEARTBEAT" and msg.get_srcSystem() == m.target_system:
            armed = bool(msg.base_mode
                         & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed and not armed_seen:
                print("armed: recording the flight")
            if armed_seen and not armed:
                print("disarmed: stopping")
                break
            armed_seen |= armed

    with open(os.path.join(a.out, "attitude.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "roll", "pitch", "yaw", "p", "q", "r",
                    "qw", "qx", "qy", "qz"])
        for tb in sorted(set(att) & set(quat)):          # same instant only
            w.writerow([f"{tb / 1000:.3f}"] + [f"{v:.7f}" for v in att[tb]]
                       + [f"{v:.7f}" for v in quat[tb]])
    with open(os.path.join(a.out, "position.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x", "y", "z", "vx", "vy", "vz",
                    "lat", "lon", "alt"])
        for tb in sorted(set(pos) & set(glob)):
            w.writerow([f"{tb / 1000:.3f}"] + [f"{v:.4f}" for v in pos[tb]]
                       + [f"{glob[tb][0]:.7f}", f"{glob[tb][1]:.7f}",
                          f"{glob[tb][2]:.3f}"])
    with open(os.path.join(a.out, "battery.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "voltage_V", "current_A", "consumed_mAh"])
        for row in bat:
            w.writerow([f"{row[0]:.3f}", f"{row[1]:.3f}", f"{row[2]:.2f}",
                        "" if row[3] is None else row[3]])
    print(f"saved {len(set(att) & set(quat))} attitude, "
          f"{len(set(pos) & set(glob))} position, {len(bat)} battery rows")


if __name__ == "__main__":
    main()
