"""Shared numbers and helpers for Chapter 22 (State Estimation and Sensor Fusion).

Every number is from a datasheet or an autopilot's source code (source given), from an
earlier chapter, or marked ASSUMED. The other Chapter 22 programs import this file, so a
number is changed in one place only.

Frames as in Chapter 4: world NED (north, east, down), body FRD (forward, right, down),
quaternions [w, x, y, z] that rotate body vectors into NED.
"""
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RESULTS = HERE / "results"
CH20 = ROOT / "labs" / "ch20"
CH18 = ROOT / "labs" / "ch18"
AP_SRC = ROOT / "tools" / "sitl" / "ardupilot"

sys.path.insert(0, str(ROOT / "labs" / "ch04" / "rotations"))
import rotlib as RL  # noqa: E402  (Chapter 4: q_mul, q_to_dcm, dcm_to_q, q_to_euler ...)

G = 9.80665
DEG = math.pi / 180.0
G_NED = np.array([0.0, 0.0, G])

# --- RD-2's sensors (Chapter 18 choices, R95-R103) ---------------------------------
IMU_HZ = 400.0                     # RD-2's loop rate (Ch 16, Ch 21): one IMU sample per loop
GYRO_ND = 0.0028 * DEG             # ICM-42688-P rate noise density, (rad/s)/sqrt(Hz), datasheet
ACC_ND = 70e-6 * G                 # ICM-42688-P accel noise density, (m/s^2)/sqrt(Hz), datasheet
# ASSUMED: what is left of rotor vibration after the IMU's own filters, as white noise
# at 400 Hz. In flight it is far larger than the chip's noise (Ch 18, Ch 21).
GYRO_VIB = 0.5 * DEG               # rad/s rms
ACC_VIB = 0.4                      # m/s^2 rms
# ASSUMED: residual turn-on biases, as after a 20 C warm-up since the start-up
# calibration (Ch 18: datasheet zero-rate offset +-0.5 deg/s, accel offset +-20 mg)
GYRO_BIAS0 = np.array([0.40, -0.30, 0.20]) * DEG          # rad/s
ACC_BIAS0 = np.array([0.08, -0.06, 0.10])                 # m/s^2
GYRO_RRW = 1e-4 * DEG              # rate random walk K, (rad/s)/sqrt(s)   (Ch 18 ASSUMED)
ACC_RRW = 4e-5                     # (m/s^2)/sqrt(s)                       (Ch 18 ASSUMED)

BARO_HZ = 50.0
BARO_NOISE = 0.15                  # m rms: MS5611 at OSR 4096 is 0.012 mbar = 0.10 m; ASSUMED
#                                    extra from prop wash in a closed, foamed box (R100)
BARO_DRIFT = 0.30                  # m: ASSUMED slow error (weather, temperature), Gauss-Markov
BARO_DRIFT_TAU = 30.0              # s

GNSS_HZ = 10.0                     # u-blox at 10 Hz (R95)
GNSS_DELAY = 0.120                 # s: ArduPilot's lag for u-blox M8/M9/M10 (AP_GPS_UBLOX.cpp)
GNSS_POS_GM = np.array([0.6, 0.6, 1.2])   # m: ASSUMED slow (multipath, atmosphere) error ...
GNSS_POS_TAU = 30.0                       # s ... correlated over half a minute
GNSS_POS_WHITE = 0.10              # m rms, ASSUMED
GNSS_VEL_NOISE = 0.08              # m/s rms, ASSUMED (Doppler velocity is far better than position)
# GNSS antenna relative to the IMU/CG, FRD, m: Ch 10 layout (mast at x -30 mm) with R77's
# 115 mm mast; about 165 mm above the CG (approximate)
GNSS_ANT = np.array([-0.030, 0.0, -0.165])

MAG_HZ = 50.0
MAG_NOISE = 0.003                  # gauss rms (3 mG, as SIM_MAG_RND 3 in Ch 18)
MAG_RESID = np.array([0.004, -0.003, 0.005])   # gauss: ASSUMED offset left after calibration (R20)

RNG_HZ = 20.0                      # downward LiDAR, TFmini-S class (R102; Ch 18: 0.1-12 m, +-6 cm)
RNG_NOISE = 0.03                   # m rms (the datasheet's +-6 cm taken as 2 sigma)
RNG_MIN, RNG_MAX = 0.1, 12.0       # m

# --- The place: Kartavya Path, New Delhi (the book's SITL home, Ch 3) ----------------
HOME = dict(lat=28.6129, lon=77.2295, alt=216.0)


def ap_mag_field(lat=HOME["lat"], lon=HOME["lon"]):
    """Earth's field from ArduPilot's own table (AP_Declination/tables.cpp, IGRF on a
    10 degree grid, interpolated as AP_Declination::get_mag_field_ef does).
    Returns (intensity gauss, declination deg, inclination deg)."""
    src = (AP_SRC / "libraries" / "AP_Declination" / "tables.cpp").read_text()

    def table(name):
        b = src[src.index(name + "["):]
        b = b[b.index("{") + 1:b.index("};") + 2]
        return [[float(x.rstrip("f")) for x in r.split(",") if x.strip()]
                for r in re.findall(r"\{([^{}]*)\}", b)]

    i, j = int((lat + 90) // 10), int((lon + 180) // 10)
    fy, fx = (lat + 90) / 10 - i, (lon + 180) / 10 - j
    out = []
    for name in ("intensity_table", "declination_table", "inclination_table"):
        T = table(name)
        out.append((1 - fy) * ((1 - fx) * T[i][j] + fx * T[i][j + 1])
                   + fy * ((1 - fx) * T[i + 1][j] + fx * T[i + 1][j + 1]))
    return tuple(out)


# Delhi from the table above (cached so that the labs run without the ArduPilot tree):
MAG_F, MAG_DEC, MAG_INC = 0.4873, 1.267, 45.22        # gauss, deg east, deg down


def mag_earth(f=MAG_F, dec=MAG_DEC, inc=MAG_INC):
    """Earth's field in NED, gauss."""
    d, i = math.radians(dec), math.radians(inc)
    return f * np.array([math.cos(i) * math.cos(d), math.cos(i) * math.sin(d), math.sin(i)])


# --- Autopilot defaults (read in the source trees in tools/sitl, Dec 2026) -----------
EKF3 = dict(  # ArduCopter 4.7, libraries/AP_NavEKF3/AP_NavEKF3.cpp, copter block
    states=24, VELNE_M_NSE=0.3, VELD_M_NSE=0.5, POSNE_M_NSE=0.5, ALT_M_NSE=2.0,
    MAG_M_NSE=0.05, GYRO_P_NSE=0.015, ACC_P_NSE=0.35, GBIAS_P_NSE=1e-3, ABIAS_P_NSE=2e-2,
    VEL_I_GATE=500, POS_I_GATE=500, HGT_I_GATE=500, MAG_I_GATE=300, GLITCH_RAD=25,
    HGT_DELAY=60, TAU_OUTPUT=25, MAG_CAL=3)
EKF2 = dict(  # PX4 v1.18, src/modules/ekf2/*.yaml; GNSS delay in sensors/vehicle_gps_position
    PREDICT_US=10000, DELAY_MAX=200, GYR_NOISE=0.015, ACC_NOISE=0.35, GYR_B_NOISE=0.001,
    ACC_B_NOISE=0.003, BARO_NOISE=3.5, BARO_GATE=5.0, GPS_P_NOISE=0.5, GPS_V_NOISE=0.3,
    GPS_P_GATE=5.0, GPS_V_GATE=5.0, MAG_NOISE=0.05, MAG_GATE=3.0, HDG_GATE=2.6,
    TAU_VEL=0.25, TAU_POS=0.25, OF_DELAY=20, RNG_DELAY=5, SENS_GPS0_DELAY=110)


# --- Small helpers -------------------------------------------------------------------
def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def rotvec_to_q(r):
    """Quaternion of a rotation vector (axis times angle, rad)."""
    a = float(np.linalg.norm(r))
    if a < 1e-12:
        return np.array([1.0, 0.5 * r[0], 0.5 * r[1], 0.5 * r[2]])
    s = math.sin(a / 2) / a
    return np.array([math.cos(a / 2), r[0] * s, r[1] * s, r[2] * s])


def q_to_rotvec(q):
    q = q if q[0] >= 0 else -q
    s = float(np.linalg.norm(q[1:]))
    if s < 1e-12:
        return 2.0 * q[1:]
    return 2.0 * math.atan2(s, q[0]) * q[1:] / s


def q_err_deg(q_est, q_true):
    """Attitude error split as (tilt, yaw) in degrees: the rotation from truth to estimate
    expressed in NED; tilt is its horizontal part, yaw its vertical part."""
    dq = RL.q_mul(q_est, RL.q_conj(q_true))           # world-frame error rotation
    r = q_to_rotvec(dq)
    return math.degrees(math.hypot(r[0], r[1])), math.degrees(r[2])


def euler_deg(q):
    return np.degrees(RL.q_to_euler(q))


def wrap_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rms(x):
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(x ** 2)))


if __name__ == "__main__":
    f, d, i = ap_mag_field()
    print(f"Delhi field (ArduPilot table): {f:.4f} G, declination {d:.3f} deg, "
          f"inclination {i:.2f} deg; NED {np.round(mag_earth(f, d, i), 4)}")
    print(f"gyro white sigma at {IMU_HZ:.0f} Hz: {math.degrees(GYRO_ND * math.sqrt(IMU_HZ)):.3f} deg/s;"
          f" with vibration {math.degrees(math.hypot(GYRO_ND * math.sqrt(IMU_HZ), GYRO_VIB)):.3f}")
    print(f"accel white sigma: {ACC_ND * math.sqrt(IMU_HZ):.4f} m/s^2; with vibration "
          f"{math.hypot(ACC_ND * math.sqrt(IMU_HZ), ACC_VIB):.3f}")
