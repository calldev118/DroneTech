"""RD-2's set-up for both autopilots, written once (Sections 25.4 to 25.7, Lab 25.1).

Every decision of the design log that becomes a parameter is listed here ONCE, with its name
in ArduCopter 4.7 and in PX4 v1.18, the requirement it comes from, and whether it can be tried
in the simulators (hardware settings such as serial ports or DShot cannot). Running the file
writes the two parameter files a ground station loads:

    rd2_ardupilot.parm   name value            (Mission Planner / QGC / MAVProxy "param load")
    rd2_px4.params       QGC's tab-separated format (vehicle, component, name, value, type)

and prints the side-by-side table used in Table 25.4.

    python labs/ch25/config/rd2_config.py

Names were checked against the source trees in tools/sitl (ArduCopter 4.7.3, PX4 v1.18.0):
ArduCopter 4.7 renamed many parameters to SI units (RTL_ALT_M, WP_SPD, LAND_SPD_MS,
ATC_ANGLE_MAX in degrees), so older tutorials that use RTL_ALT in centimetres are out of date.
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent

# RD-2's geometry and battery (Chapter 20 model, design log R71-R73)
ARM_XY = 0.1591          # m, hub x and y from the centre (450 mm frame, 45 deg arms)
KM = 0.01634             # m, rotor yaw torque / thrust (Chapter 20)
CAPACITY = 8400          # mAh, two P45B 4S1P packs in parallel (nominal; use the measured sum)

# (topic, what, ArduPilot {name: value}, PX4 {name: value}, requirement, in SITL?)
# "in SITL?" is True, False, or "ap": ArduPilot's SITL takes the frame from its parameters,
# but PX4's SIH brings its own airframe, so the frame row is loaded in ArduPilot's SITL only.
DECISIONS = [
    # ---- frame and outputs -----------------------------------------------------------
    ("Frame", "quad X, motor 1 front right (CCW)",
     dict(FRAME_CLASS=1, FRAME_TYPE=1),
     dict(SYS_AUTOSTART=4001, CA_ROTOR_COUNT=4,
          CA_ROTOR0_PX=ARM_XY, CA_ROTOR0_PY=ARM_XY, CA_ROTOR0_KM=KM,
          CA_ROTOR1_PX=-ARM_XY, CA_ROTOR1_PY=-ARM_XY, CA_ROTOR1_KM=KM,
          CA_ROTOR2_PX=ARM_XY, CA_ROTOR2_PY=-ARM_XY, CA_ROTOR2_KM=-KM,
          CA_ROTOR3_PX=-ARM_XY, CA_ROTOR3_PY=ARM_XY, CA_ROTOR3_KM=-KM),
     "Ch 20", "ap"),
    ("ESC protocol", "bidirectional DShot600 on outputs 1-4 (rpm for the notch)",
     dict(MOT_PWM_TYPE=6, SERVO_BLH_BDMASK=15, SERVO_BLH_POLES=12),   # 9N12P (R68; was 14)
     dict(PWM_MAIN_TIM0=-6),
     "R67, R68", False),
    ("Thrust curve", "thrust = e u^2 + (1 - e) u, e from the thrust stand",
     dict(MOT_THST_EXPO=0.07), dict(THR_MDL_FAC=0.07), "R130", True),
    ("Battery scaling", "voltage and current of the motor battery",
     dict(MOT_BAT_VOLT_MAX=16.8, MOT_BAT_VOLT_MIN=13.2),
     dict(BAT1_N_CELLS=4, BAT1_V_CHARGED=4.2, BAT1_V_EMPTY=3.3),
     "R130, R73", True),
    # ---- ports ---------------------------------------------------------------------------
    ("TELEM1", "telemetry radio, MAVLink 2 at 57,600 baud",
     dict(SERIAL1_PROTOCOL=2, SERIAL1_BAUD=57),
     dict(MAV_0_CONFIG=101, SER_TEL1_BAUD=57600), "R95", False),
    ("TELEM2", "companion computer at 921,600 baud (Ch 30)",
     dict(SERIAL2_PROTOCOL=2, SERIAL2_BAUD=921),
     dict(MAV_1_CONFIG=102, SER_TEL2_BAUD=921600), "R95", False),
    ("TELEM3", "ExpressLRS receiver, CRSF at 420,000 baud",
     dict(SERIAL5_PROTOCOL=23, RC_OPTIONS=8192),
     dict(RC_CRSF_PRT_CFG=103), "R90, R95", False),
    ("GPS1", "u-blox GNSS + compass, auto baud",
     dict(SERIAL3_PROTOCOL=5, GPS1_TYPE=1),
     dict(GPS_1_CONFIG=201, SER_GPS1_BAUD=0), "R95", False),
    # ---- sensors and estimator -------------------------------------------------------------
    ("IMUs", "both IMUs feed their own EKF lane",
     dict(EK3_IMU_MASK=3), dict(EKF2_MULTI_IMU=2, SENS_IMU_MODE=0), "R103", False),
    ("Compass", "current-based motor compensation; field check before arming",
     dict(COMPASS_MOTCT=2, ARMING_MAGTHRESH=100), dict(CAL_MAG_COMP_TYP=2, COM_ARM_MAG_STR=1),
     "R101", False),
    # ---- flight limits -------------------------------------------------------------------
    ("Lean limit", "30 deg", dict(ATC_ANGLE_MAX=30), dict(MPC_TILTMAX_AIR=30), "R34, R132", True),
    ("Mission speed", "10 m/s (best range 12.5)", dict(WP_SPD=10), dict(MPC_XY_CRUISE=10),
     "R34", True),
    ("Descent speed", "at most 1.5 m/s vertically (vortex ring)",
     dict(WP_SPD_DN=1.5), dict(MPC_Z_V_AUTO_DN=1.5, MPC_Z_VEL_MAX_DN=1.5), "R32", True),
    ("Landing speed", "0.5 m/s for the last metres", dict(LAND_SPD_MS=0.5),
     dict(MPC_LAND_SPEED=0.5), "R32", True),
    ("Return height", "30 m: above the trees and poles around the fields",
     dict(RTL_ALT_M=30), dict(RTL_RETURN_ALT=30, RTL_DESCEND_ALT=10), "R8", True),
    # ---- failsafes -----------------------------------------------------------------------
    ("RC loss", "no frame for 0.3 s -> return home (also in Auto)",
     dict(FS_THR_ENABLE=1, RC_FS_TIMEOUT=0.3), dict(NAV_RCL_ACT=2, COM_RC_LOSS_T=0.3,
                                                   COM_RCL_EXCEPT=0),
     "R8, R91", True),
    ("GCS loss", "no ground-station heartbeat -> return, but an Auto mission continues",
     dict(FS_GCS_ENABLE=1, FS_GCS_TIMEOUT=5, FS_OPTIONS=2 | 16),
     dict(NAV_DLL_ACT=2, COM_DL_LOSS_T=10, COM_DLL_EXCEPT=1), "R144", True),
    ("Battery", "return at 20 % left, land at 10 % (mAh first, sag-compensated volts as backup)",
     dict(BATT_CAPACITY=CAPACITY, BATT_LOW_MAH=int(0.2 * CAPACITY),
          BATT_CRT_MAH=int(0.1 * CAPACITY), BATT_FS_LOW_ACT=2, BATT_FS_CRT_ACT=1,
          BATT_LOW_VOLT=13.9, BATT_CRT_VOLT=13.2, BATT_FS_VOLTSRC=1, BATT_ARM_VOLT=16.4),
     dict(BAT1_CAPACITY=CAPACITY, BAT_LOW_THR=0.30, BAT_CRIT_THR=0.20, BAT_EMERGEN_THR=0.10,
          COM_LOW_BAT_ACT=3),                 # PX4: warn 30 %, return 20 %, land 10 %
     "R62, R73", True),
    ("Geofence", "cylinder 470 m radius, 115 m high (R13's 500 m and 120 m less the overshoot)"
     "; breach -> return",
     dict(FENCE_ENABLE=1, FENCE_TYPE=3, FENCE_RADIUS=470, FENCE_ALT_MAX=115, FENCE_ACTION=1),
     dict(GF_ACTION=3, GF_MAX_HOR_DIST=470, GF_MAX_VER_DIST=115), "R13, R146", True),
    ("Position loss", "estimator unhealthy -> land where it is",
     dict(FS_EKF_ACTION=1, FS_EKF_THRESH=0.8), dict(COM_POS_FS_EPH=5), "R6", True),
    ("Crash check", "disarm after a crash (30 deg off target for 2 s while nearly still)",
     dict(FS_CRASH_CHECK=1), dict(FD_FAIL_R=60, FD_FAIL_P=60), "Ch 41", True),
    # ---- logging -------------------------------------------------------------------------
    ("Logging", "log while armed; raw IMU only on test flights",
     dict(LOG_DISARMED=0, LOG_FILE_DSRMROT=1), dict(SDLOG_MODE=0, SDLOG_PROFILE=1), "R135", True),
]


# Changes decided after Chapter 25, kept apart so that the labs of Chapters 25 to 43 still
# run the table they were written with. ECO-44 (Chapter 44's audit, R312) brings in R211
# (Ch 34: battery return by SmartRTL) and R278 (Ch 41: continue any landing).
ECO_44 = dict(FS_OPTIONS=26, BATT_FS_LOW_ACT=3)

# Until Chapter 39 the frame row was marked "not in SITL" for both autopilots, and ArduPilot's
# SITL kept copter.parm's FRAME_TYPE 0 (a + mixer). Lab 39.3 sets this False to show that.
AP_FRAME_IN_SITL = True


def ap_params(sitl_only=False, eco=False):
    """ArduPilot's parameters; sitl_only leaves out what the simulator cannot take;
    eco=True applies the later changes (the release file, R312)."""
    out = {}
    for topic, what, ap, px, req, sitl in DECISIONS:
        if sitl is True or not sitl_only or (sitl == "ap" and AP_FRAME_IN_SITL):
            out.update(ap)
    if eco:
        out.update(ECO_44)
    return out


def px4_params(sitl_only=False):
    out = {}
    for topic, what, ap, px, req, sitl in DECISIONS:
        if sitl is True or not sitl_only:
            out.update(px)
    return out


def is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def write_files(folder=HERE):
    ap = ap_params()
    (folder / "rd2_ardupilot.parm").write_text(
        "# RD-2 for ArduCopter 4.7 (labs/ch25/config/rd2_config.py); gains: Ch 23 (R129-R135)\n"
        + "".join(f"{k} {v}\n" for k, v in ap.items()))
    px = px4_params()
    lines = ["# Onboard parameters for Vehicle 1 (RD-2, PX4 v1.18, labs/ch25/config/rd2_config.py)",
             "#", "# Vehicle-Id Component-Id Name Value Type"]
    for k, v in px.items():
        lines.append(f"1\t1\t{k}\t{v}\t{6 if is_int(v) else 9}")   # 6 = INT32, 9 = REAL32
    (folder / "rd2_px4.params").write_text("\n".join(lines) + "\n")
    rel = ap_params(eco=True)
    (folder / "rd2_ardupilot_release.parm").write_text(
        "# RD-2 for ArduCopter 4.7, release file: the decision table with ECO-44 (R312)\n"
        + "".join(f"{k} {v}\n" for k, v in rel.items()))
    return ap, px


def table():
    rows = []
    for topic, what, ap, px, req, sitl in DECISIONS:
        a = ", ".join(f"{k} {v}" for k, v in list(ap.items())[:3]) + (" ..." if len(ap) > 3 else "")
        p = ", ".join(f"{k} {v}" for k, v in list(px.items())[:3]) + (" ..." if len(px) > 3 else "")
        rows.append((topic, what, a, p, req, {True: "yes", "ap": "ArduPilot only"}.get(sitl, "no")))
    return rows


if __name__ == "__main__":
    ap, px = write_files()
    print(f"wrote rd2_ardupilot.parm ({len(ap)} parameters), rd2_ardupilot_release.parm "
          f"(with ECO-44) and rd2_px4.params ({len(px)})")
    for r in table():
        print(" | ".join(r))
