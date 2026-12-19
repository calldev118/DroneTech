"""Lab 22.3, part 2: a real autopilot's log. Fly ArduCopter SITL, then read its log.

    tools/sitl/venv/bin/python labs/ch22/sitl/sitl_log.py          # about 4 minutes
    tools/sitl/venv/bin/python labs/ch22/sitl/sitl_log.py --parse  # only re-read the last log

Starts the real ArduCopter 4.7 SITL at the book's Delhi home, with a little sensor noise
(SIM_ACC1_RND, SIM_GYR1_RND, SIM_BARO_RND, SIM_MAG_RND), GPS at 10 Hz with 100 ms lag, and
the IMU logged at the loop rate (LOG_BITMASK bit 18, IMU_FAST). It flies a 20 m square at
10 m in AUTO; while it flies to the second corner the simulated GPS is pushed 15 m north
for 5 s (SIM_GPS1_GLTCH_X, in degrees of latitude). Then it returns and lands.

The dataflash log (.BIN) is read with pymavlink's DFReader and saved as
results/sitl_log.npz in the same layout as flightlog.npz, plus EKF3's own estimate (XKF1),
its innovation test ratios (XKF4) and the simulator's truth (SIM, SIM2). ekf_nav.py --sitl
then runs the book's filter on the same IMU, GPS, baro and compass data.
"""
import argparse
import glob
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from pymavlink import mavutil, DFReader

LAB = Path(__file__).resolve().parents[1]
ROOT = LAB.parents[1]
AP = ROOT / "tools" / "sitl" / "ardupilot"
RUN = ROOT / "tools" / "sitl" / "run-ch22"
RES = LAB / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch03" / "sitl"))
import fly_mission as FM  # noqa: E402  (Chapter 3: mission upload, arming)

HOME = (28.6129, 77.2295, 216.0)
GPS_LAG = 0.100                                  # SIM_GPS1_LAG_MS 100 (its default)
GLITCH_M = 15.0
SIM = {"SIM_ACC1_RND": 0.5, "SIM_GYR1_RND": 0.5, "SIM_BARO_RND": 0.2, "SIM_MAG_RND": 3.0,
       "SIM_GPS1_HZ": 10, "LOG_DISARMED": 0, "WP_SPD": 5.0}


def set_param(m, name, value):
    for _ in range(5):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value),
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        while msg is not None and msg.param_id != name:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        if msg is not None and abs(msg.param_value - value) < 1e-6 * max(1, abs(value)):
            return
    raise SystemExit(f"could not set {name}")


def get_param(m, name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    while msg is not None and msg.param_id != name:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    return msg.param_value


def boot_ms(m):
    msg = m.recv_match(type="SYSTEM_TIME", blocking=True, timeout=5)
    return msg.time_boot_ms if msg else None


def fly():
    RUN.mkdir(parents=True, exist_ok=True)
    for f in glob.glob(str(RUN / "logs" / "*.BIN")):     # our own old logs from this lab
        os.remove(f)
    cmd = ["nice", "-n", "10", str(AP / "build" / "sitl" / "bin" / "arducopter"),
           "--model", "quad", "--speedup", "1", "-I0", "-w",
           "--defaults", str(AP / "Tools" / "autotest" / "default_params" / "copter.parm"),
           "--home", f"{HOME[0]},{HOME[1]},{HOME[2]},0"]
    log = open(RUN / "sitl.log", "w")
    sim = subprocess.Popen(cmd, cwd=RUN, stdout=log, stderr=subprocess.STDOUT,
                           start_new_session=True)
    events = {}
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        FM.wait_autopilot(m)
        for k, v in SIM.items():
            set_param(m, k, v)
        mask = int(get_param(m, "LOG_BITMASK")) | (1 << 18)
        set_param(m, "LOG_BITMASK", mask)
        events["LOG_BITMASK"] = mask
        FM.set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)
        FM.set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, 5)
        FM.set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_SYSTEM_TIME, 5)
        lat, lon = FM.wait_position(m)
        FM.ALT_M = 10.0
        FM.LEGS_NE_M = [(20, 0), (20, 20), (0, 20)]
        FM.upload(m, FM.mission_items(m, lat, lon, True))
        m.set_mode("GUIDED")
        FM.arm(m)
        m.set_mode("AUTO")
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0, 0, 0, 0, 0, 0, 0)
        print("flying the square")
        t0, glitch_on, armed_seen = time.time(), None, True
        while time.time() - t0 < 300:
            msg = m.recv_match(type=["MISSION_CURRENT", "HEARTBEAT", "STATUSTEXT"],
                               blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                print("  AP:", msg.text)
            if msg.get_type() == "MISSION_CURRENT" and msg.seq == 3 and glitch_on is None \
                    and "glitch_on_ms" not in events:
                time.sleep(2.0)
                set_param(m, "SIM_GPS1_GLTCH_X", GLITCH_M / 111319.5)
                glitch_on = time.time()
                events["glitch_on_ms"] = boot_ms(m)
                print(f"  GPS glitch on at {events['glitch_on_ms']} ms")
            if glitch_on is not None and time.time() - glitch_on > 5.0:
                set_param(m, "SIM_GPS1_GLTCH_X", 0.0)
                events["glitch_off_ms"] = boot_ms(m)
                print(f"  GPS glitch off at {events['glitch_off_ms']} ms")
                glitch_on = None
            if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == m.target_system:
                armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if armed_seen and not armed and time.time() - t0 > 20:
                    print("  landed and disarmed")
                    break
        time.sleep(3)
    finally:
        os.killpg(sim.pid, 15)                    # stop only the SITL we started
        sim.wait(timeout=20)
    (RES / "sitl_events.json").write_text(json.dumps(events, indent=1))


def ned(lat, lon, alt):
    r = 6378137.0
    n = math.radians(lat - HOME[0]) * r
    e = math.radians(lon - HOME[1]) * r * math.cos(math.radians(HOME[0]))
    return n, e, -(alt - HOME[2])


def parse():
    files = sorted(glob.glob(str(RUN / "logs" / "*.BIN")), key=os.path.getmtime)
    if not files:
        raise SystemExit("no .BIN log in " + str(RUN / "logs"))
    log = DFReader.DFReader_binary(files[-1], zero_time_base=True)
    want = ["IMU", "GPS", "BARO", "MAG", "XKF1", "XKF4", "SIM", "SIM2"]
    rows = {k: [] for k in want}
    while True:
        msg = log.recv_match(type=want)
        if msg is None:
            break
        t = msg.get_type()
        d = msg.to_dict()
        inst = d.get("I", d.get("C", 0))
        if inst != 0:                             # first IMU, GPS, baro, compass, EKF core
            continue
        T = d["TimeUS"] * 1e-6
        if t == "IMU":
            rows[t].append((T, d["GyrX"], d["GyrY"], d["GyrZ"], d["AccX"], d["AccY"], d["AccZ"]))
        elif t == "GPS" and d["Status"] >= 3:
            n, e, dn = ned(d["Lat"], d["Lng"], d["Alt"])
            c = math.radians(d["GCrs"])
            rows[t].append((T, n, e, dn, d["Spd"] * math.cos(c), d["Spd"] * math.sin(c), d["VZ"]))
        elif t == "BARO":
            rows[t].append((T, d["Alt"]))
        elif t == "MAG":
            rows[t].append((T, d["MagX"] / 1000, d["MagY"] / 1000, d["MagZ"] / 1000))
        elif t == "XKF1":
            rows[t].append((T, d["Roll"], d["Pitch"], d["Yaw"], d["VN"], d["VE"], d["VD"],
                            d["PN"], d["PE"], d["PD"], d["GX"], d["GY"], d["GZ"]))
        elif t == "XKF4":
            rows[t].append((T, d["SV"], d["SP"], d["SH"], d["SM"]))
        elif t == "SIM":
            rows[t].append((T, d["Roll"], d["Pitch"], d["Yaw"], d["Q1"], d["Q2"], d["Q3"], d["Q4"]))
        elif t == "SIM2":
            rows[t].append((T, d["PN"], d["PE"], d["PD"], d["VN"], d["VE"], d["VD"]))
    A = {k: np.array(v) for k, v in rows.items()}
    imu, gps, sim, sim2 = A["IMU"], A["GPS"], A["SIM"], A["SIM2"]
    t_imu = imu[:, 0]
    # truth at the IMU times
    q_true = np.array([np.interp(t_imu, sim[:, 0], sim[:, j]) for j in range(4, 8)]).T
    q_true /= np.linalg.norm(q_true, axis=1)[:, None]
    p_true = np.array([np.interp(t_imu, sim2[:, 0], sim2[:, j]) for j in range(1, 4)]).T
    v_true = np.array([np.interp(t_imu, sim2[:, 0], sim2[:, j]) for j in range(4, 7)]).T
    out = dict(
        t=t_imu, imu_t=t_imu, gyro=imu[:, 1:4], acc=imu[:, 4:7], q=q_true, p=p_true, v=v_true,
        gnss_arrive=gps[:, 0], gnss_t=gps[:, 0] - GPS_LAG, gnss_p=gps[:, 1:4], gnss_v=gps[:, 4:7],
        baro_t=A["BARO"][:, 0], baro=A["BARO"][:, 1], mag_t=A["MAG"][:, 0], mag=A["MAG"][:, 1:4],
        xkf1=A["XKF1"], xkf4=A["XKF4"], sim=sim, sim2=sim2, log_file=os.path.basename(files[-1]))
    np.savez_compressed(RES / "sitl_log.npz", **out)
    dt = np.diff(t_imu)
    print(f"{out['log_file']}: {len(t_imu)} IMU samples ({1 / np.median(dt):.0f} Hz) over "
          f"{t_imu[-1] - t_imu[0]:.0f} s, {len(gps)} GPS ({1 / np.median(np.diff(gps[:, 0])):.1f} Hz),"
          f" {len(A['BARO'])} baro, {len(A['MAG'])} compass, {len(A['XKF1'])} XKF1, "
          f"{len(sim)} SIM, {len(sim2)} SIM2")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parse", action="store_true")
    a = ap.parse_args()
    RES.mkdir(exist_ok=True)
    if not a.parse:
        fly()
    parse()


if __name__ == "__main__":
    main()
