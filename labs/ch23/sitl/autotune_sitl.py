"""Lab 23.3: run ArduCopter's real AUTOTUNE on RD-2 in SITL, then judge its answer.

    tools/sitl/venv/bin/python labs/ch23/sitl/autotune_sitl.py          # 2 to 3 minutes
    tools/sitl/venv/bin/python labs/ch23/sitl/autotune_sitl.py --parse  # re-read the last log

1. Writes rd2_sitl.json, a SITL frame description of RD-2 built from Chapter 20's model
   (mass, arm, inertia, thrust curve, hover share, drag, rotor damping), and rd2.parm.
2. Starts ArduCopter 4.7 SITL with that frame (X layout), takes off to 15 m, switches to LOITER
   and then AUTOTUNE (roll and pitch: AUTOTUNE_AXES 3, AUTOTUNE_AGGR 0.075).
3. When the tune ends ("AutoTune: Success") it lands IN AUTOTUNE mode, so the disarm saves
   the new gains (AC_AutoTune::disarmed), and reads them back.
4. Reads the dataflash log: the ATUN records (each twitch: axis, step, measured rates, the
   gains being tried) and saves results/autotune_sitl.json / .npz.

What SITL leaves out (it matters, see Section 23.8): SITL's motors have no lag, only an
optional slew limit (SIM_Motor.cpp), while RD-2's motors take 86 ms (Chapter 20); its yaw
torque is a fixed 0.05 x arm x thrust; and its rotational damping uses one number for all
three axes (refRotRate). check_gains.py then tests the gains AUTOTUNE found on the book's own
RD-2 model, motor lag included.
"""
import argparse
import glob
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from pymavlink import mavutil, DFReader

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
AP = ROOT / "tools" / "sitl" / "ardupilot"
RUN = ROOT / "tools" / "sitl" / "run-ch23"
RES = LAB / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch03" / "sitl"))
sys.path.insert(0, str(ROOT / "labs" / "ch22" / "sitl"))
import fly_mission as FM  # noqa: E402  (Chapter 3: arming, message rates)
from sitl_log import set_param, get_param  # noqa: E402  (Chapter 22)

HOME = (28.6129, 77.2295, 216.0)
SPEEDUP = 5
GAINS = [f"ATC_{k}_{ax}_{g}" for k, ax, g in
         [("RAT", "RLL", "P"), ("RAT", "RLL", "I"), ("RAT", "RLL", "D"), ("RAT", "PIT", "P"),
          ("RAT", "PIT", "I"), ("RAT", "PIT", "D"), ("ANG", "RLL", "P"), ("ANG", "PIT", "P")]] + \
    ["ATC_ACC_R_MAX", "ATC_ACC_P_MAX", "MOT_THST_HOVER"]


def frame_json():
    """RD-2 for ArduPilot's SITL (libraries/SITL/SIM_Frame.cpp keys)."""
    sys.path.insert(0, str(ROOT / "labs" / "ch20"))
    import rd2model as RD
    arm_y = RD.R_ARM * math.sin(math.radians(45))
    a_damp = 4 * RD.DTDV_HOVER * arm_y ** 2 / RD.IXX       # 1.50 1/s, as in Chapter 21
    t_ref = 11.02                     # N per rotor at full command, 16.8 V (rd2fc.params)
    hover_share = RD.WEIGHT / 4 / t_ref
    drag_angle = math.degrees(math.atan(RD.DRAG_8MS / RD.WEIGHT))
    i_hover = 4 * RD.I_HOVER          # A: 4 motors x 6.61 A at a 14.56 V bus (Chapter 20)
    return {
        "mass": round(RD.MASS, 4),
        "diagonal_size": RD.R_ARM,    # SITL uses it as the centre-to-motor distance
        "refSpd": 8.0, "refAngle": round(drag_angle, 2),
        "refVoltage": 14.56, "refCurrent": round(i_hover, 2),
        "refAlt": HOME[2], "refTempC": 25, "refBatRes": round(RD.R_SUPPLY, 4),
        "maxVoltage": 16.8, "battCapacityAh": 0,
        "propExpo": 0.07,
        # SITL's damping: rot_accel -= gyro * radians(400) / refRotRate -> a = 6.98 / refRotRate
        "refRotRate": round(math.radians(400) / a_damp, 3),
        "hoverThrOut": round(hover_share, 3),
        "pwmMin": 1000, "pwmMax": 2000, "spin_min": 0.15, "spin_max": 0.95, "slew_max": 0,
        "disc_area": round(4 * RD.DISK, 4),
        "mdrag_coef": 0.062,
        "moment_inertia": [round(RD.IXX, 5), round(RD.IYY, 5), round(RD.IZZ, 5)],
        "num_motors": 4,
    }


PARAMS = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1,                       # quad X, like RD-2
    "MOT_THST_EXPO": 0.07, "MOT_THST_HOVER": 0.42,
    "MOT_BAT_VOLT_MAX": 16.8, "MOT_BAT_VOLT_MIN": 13.2,
    "MOT_SPIN_MIN": 0.15, "MOT_SPIN_MAX": 0.95, "MOT_SPIN_ARM": 0.10,
    "AUTOTUNE_AXES": 3, "AUTOTUNE_AGGR": 0.075,
    "SIM_BATT_VOLTAGE": 16.8, "LOG_DISARMED": 0, "DISARM_DELAY": 5,
}


def rc(m, thr=1500):
    m.mav.rc_channels_override_send(m.target_system, m.target_component,
                                    1500, 1500, thr, 1500, 0, 0, 0, 0)


def hold(m, secs, thr=1500):
    """Keep re-sending the stick override for secs of wall time. ArduPilot drops an override
    after RC_OVERRIDE_TIME (3 s of SIMULATED time, only 0.6 s of ours at speed-up 5), and a
    throttle that falls to zero blocks AUTOTUNE ("init failed")."""
    t0 = time.time()
    while time.time() - t0 < secs:
        rc(m, thr)
        m.recv_match(blocking=True, timeout=0.05)


def wait_alt(m, alt, timeout=120, thr=None):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if thr is not None:
            rc(m, thr)
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1)
        if msg and msg.relative_alt / 1000 >= alt:
            return
    raise SystemExit("did not reach the altitude")


def fly():
    RUN.mkdir(parents=True, exist_ok=True)
    for f in glob.glob(str(RUN / "logs" / "*.BIN")):      # our own old logs from this lab
        os.remove(f)
    fj = HERE / "rd2_sitl.json"
    fj.write_text(json.dumps(frame_json(), indent=1))
    # SITL opens files relative to its working folder (it strips a leading '/'), so the frame
    # file is copied next to it
    (RUN / fj.name).write_text(fj.read_text())
    parm = HERE / "rd2.parm"
    parm.write_text("".join(f"{k} {v}\n" for k, v in PARAMS.items()))
    cmd = ["nice", "-n", "15", str(AP / "build" / "sitl" / "bin" / "arducopter"),
           "--model", f"x:{fj.name}", "--speedup", str(SPEEDUP), "-I0", "-w",
           "--defaults", f"{AP / 'Tools' / 'autotest' / 'default_params' / 'copter.parm'},{parm}",
           "--home", f"{HOME[0]},{HOME[1]},{HOME[2]},0"]
    log = open(RUN / "sitl.log", "w")
    sim = subprocess.Popen(cmd, cwd=RUN, stdout=log, stderr=subprocess.STDOUT,
                           start_new_session=True)
    out = {"speedup": SPEEDUP, "frame": frame_json(), "params": PARAMS, "text": []}
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        FM.wait_autopilot(m)
        out["before"] = {g: get_param(m, g) for g in GAINS}
        FM.set_interval(m, mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)
        FM.wait_position(m)
        m.set_mode("GUIDED")
        FM.arm(m)
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 15.0)
        wait_alt(m, 14.0)
        hold(m, 1.0)
        m.set_mode("LOITER")
        hold(m, 1.0)
        m.set_mode(15)                                        # AUTOTUNE
        print("AUTOTUNE asked for", flush=True)
        t0, done = time.time(), False
        while time.time() - t0 < 3600 / SPEEDUP * 2:
            rc(m, 1500)                                       # sticks centred: hold height
            msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=0.1)
            if msg is None:
                continue
            txt = msg.text.strip()
            out["text"].append(txt)
            print("  AP:", txt, flush=True)
            if "AutoTune: Success" in txt:
                done = True
                break
            if "Failed" in txt or "failed" in txt:
                break
        out["success"] = done
        out["wall_s"] = time.time() - t0
        if done:
            print("landing in AUTOTUNE so the disarm saves the gains")
            t1 = time.time()
            while time.time() - t1 < 300:
                rc(m, 1000)
                hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.1)
                if hb and hb.get_srcSystem() == m.target_system and \
                        not hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    break
            time.sleep(2)
            out["after"] = {g: get_param(m, g) for g in GAINS}
            for g in GAINS:
                print(f"  {g:16s} {out['before'][g]:9.5f} -> {out['after'][g]:9.5f}")
    finally:
        os.killpg(sim.pid, 15)                                # stop only the SITL we started
        sim.wait(timeout=20)
    (RES / "autotune_sitl.json").write_text(json.dumps(out, indent=1))


def parse():
    files = sorted(glob.glob(str(RUN / "logs" / "*.BIN")), key=os.path.getmtime)
    if not files:
        raise SystemExit("no .BIN log in " + str(RUN / "logs"))
    log = DFReader.DFReader_binary(files[-1], zero_time_base=True)
    rows, att = [], []
    while True:
        msg = log.recv_match(type=["ATUN", "ATT"])
        if msg is None:
            break
        d = msg.to_dict()
        if msg.get_type() == "ATUN":
            rows.append((d["TimeUS"] * 1e-6, d["Axis"], d["TuneStep"], d["Targ"], d["Min"],
                         d["Max"], d["RP"], d["RD"], d["SP"], d["ddt"]))
        else:
            att.append((d["TimeUS"] * 1e-6, d["DesRoll"], d["Roll"], d["DesPitch"], d["Pitch"]))
    a = np.array(rows)
    np.savez_compressed(RES / "autotune_sitl.npz", atun=a, att=np.array(att))
    print(f"{os.path.basename(files[-1])}: {len(a)} ATUN records over "
          f"{a[-1, 0] - a[0, 0]:.0f} s of flight")


def main():
    # a plain SIGTERM (e.g. from `timeout`) must still run fly()'s clean-up and stop the SITL
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(1))
    ap = argparse.ArgumentParser()
    ap.add_argument("--parse", action="store_true")
    a = ap.parse_args()
    RES.mkdir(exist_ok=True)
    if not a.parse:
        fly()
    parse()


if __name__ == "__main__":
    main()
