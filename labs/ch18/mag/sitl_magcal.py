"""Lab 18.2, part 2: ArduPilot's own compass calibration, in SITL (Chapter 18).

  tools/sitl/venv/bin/python labs/ch18/mag/sitl_magcal.py      # about 2 minutes

Runs the real ArduCopter 4.7 SITL with its "calibration" vehicle model, a
frame that only rotates: with servo 5 at 1250 us it turns itself through a
set of calibration poses.  The simulated compass is given a hard and soft
iron error (SIM_MAG1_OFS, SIM_MAG1_DIA, SIM_MAG1_ODI); the compass parameters
start at "no correction".  ArduPilot's calibrator (AP_Compass/CompassCalibrator)
is started with MAV_CMD_DO_START_MAG_CAL, exactly as Mission Planner does,
while the raw readings (RAW_IMU, mGauss) are recorded.

Saves results/sitl_mag_raw.csv and results/sitl_mag_report.txt; then
`python3 labs/ch18/mag/ellipsoid.py --sitl` fits the same raw readings with
the book's code and compares the two answers with the truth.
"""
import os
import subprocess
import time
from pathlib import Path

from pymavlink import mavutil

LAB = Path(__file__).resolve().parents[1]
ROOT = LAB.parents[1]
AP = ROOT / "tools" / "sitl" / "ardupilot"
RUN = ROOT / "tools" / "sitl" / "run-ch18"
RES = LAB / "results"

TRUTH = {"SIM_MAG1_OFS_X": -110.0, "SIM_MAG1_OFS_Y": 65.0, "SIM_MAG1_OFS_Z": 180.0,
         "SIM_MAG1_DIA_X": 0.9453, "SIM_MAG1_DIA_Y": 1.0666, "SIM_MAG1_DIA_Z": 0.9915,
         "SIM_MAG1_ODI_X": -0.0409, "SIM_MAG1_ODI_Y": 0.0199, "SIM_MAG1_ODI_Z": -0.0325,
         "SIM_MAG_RND": 3.0}
START = {"COMPASS_OFS_X": 0.0, "COMPASS_OFS_Y": 0.0, "COMPASS_OFS_Z": 0.0,
         "COMPASS_DIA_X": 1.0, "COMPASS_DIA_Y": 1.0, "COMPASS_DIA_Z": 1.0,
         "COMPASS_ODI_X": 0.0, "COMPASS_ODI_Y": 0.0, "COMPASS_ODI_Z": 0.0,
         "COMPASS_AUTO_ROT": 0, "SERVO5_FUNCTION": 0}


def set_param(m, name, value):
    for _ in range(5):
        m.mav.param_set_send(1, 1, name.encode(), float(value),
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        while msg is not None and msg.param_id != name:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        if msg is not None and abs(msg.param_value - value) < 1e-4:
            return
    raise SystemExit(f"could not set {name}")


def command(m, cmd, *p):
    p = list(p) + [0] * (7 - len(p))
    m.mav.command_long_send(1, 1, cmd, 0, *p)


def main():
    RUN.mkdir(parents=True, exist_ok=True)
    RES.mkdir(exist_ok=True)
    sim_cmd = ["nice", "-n", "10", str(AP / "build" / "sitl" / "bin" / "arducopter"),
               "--model", "calibration", "--speedup", "1", "-I0", "-w",
               "--defaults", str(AP / "Tools" / "autotest" / "default_params" / "copter.parm"),
               "--home", "28.6129,77.2295,216,0"]
    log = open(RUN / "sitl.log", "w")
    sim = subprocess.Popen(sim_cmd, cwd=RUN, stdout=log, stderr=subprocess.STDOUT,
                           start_new_session=True)
    raw, report = [], None
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255,
                                       source_component=190)
        m.wait_heartbeat(timeout=60)
        for k, v in {**TRUTH, **START}.items():
            set_param(m, k, v)
        # RAW_IMU (id 27) every 40 ms
        command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 27, 40000)
        # Copter streams nothing by default: ask for MAG_CAL_PROGRESS and REPORT too
        command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 191, 250000)
        command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 192, 250000)
        time.sleep(3)
        # servo 5 = 1250 us: the calibration model turns through its poses
        command(m, mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 5, 1250)
        time.sleep(1)
        # start the calibration of compass 1: mask 1, no retry, no autosave
        command(m, mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL, 1, 0, 0, 0, 0)
        t0 = time.time()
        last_pct = -1
        while time.time() - t0 < 240:
            msg = m.recv_match(type=["RAW_IMU", "MAG_CAL_PROGRESS", "MAG_CAL_REPORT",
                                     "STATUSTEXT"], blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "RAW_IMU":
                raw.append((time.time() - t0, msg.xmag, msg.ymag, msg.zmag))
            elif t == "MAG_CAL_PROGRESS" and msg.compass_id == 0:
                if msg.completion_pct // 10 != last_pct // 10:
                    print(f"  progress {msg.completion_pct} %")
                last_pct = msg.completion_pct
            elif t == "STATUSTEXT" and "Mag" in msg.text or t == "STATUSTEXT" and "ompass" in msg.text:
                print("  AP:", msg.text)
            elif t == "MAG_CAL_REPORT" and msg.compass_id == 0:
                report = msg
                break
    finally:
        os.killpg(sim.pid, 15)                  # stop only the SITL we started
        sim.wait(timeout=20)

    with open(RES / "sitl_mag_raw.csv", "w") as f:
        f.write("t_s,x_mG,y_mG,z_mG\n")
        for r in raw:
            f.write(f"{r[0]:.3f},{r[1]},{r[2]},{r[3]}\n")
    if report is None:
        raise SystemExit("no MAG_CAL_REPORT received")
    lines = [f"ArduCopter SITL compass calibration (model 'calibration', Delhi home), "
             f"{len(raw)} RAW_IMU readings in {raw[-1][0]:.0f} s",
             f"cal_status {report.cal_status} (4 = success), fitness {report.fitness:.2f} mG",
             f"ofs {report.ofs_x:.2f} {report.ofs_y:.2f} {report.ofs_z:.2f}",
             f"diag {report.diag_x:.4f} {report.diag_y:.4f} {report.diag_z:.4f}",
             f"offdiag {report.offdiag_x:.4f} {report.offdiag_y:.4f} {report.offdiag_z:.4f}",
             f"scale_factor {getattr(report, 'scale_factor', float('nan')):.4f}",
             "truth: " + ", ".join(f"{k}={v}" for k, v in TRUTH.items())]
    txt = "\n".join(lines)
    (RES / "sitl_mag_report.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
