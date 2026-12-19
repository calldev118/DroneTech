"""Check this chapter's maths against a real autopilot (Chapter 4, Lab 4.1).

  python3 check_with_autopilot.py sample_run      # or your own --out folder

Uses the files written by record_attitude.py during the Lab 3.1 mission:
 1. rotations: our quaternion -> Euler conversion against ArduPilot's own
    ATTITUDE message (the same attitude, sent at the same instant);
 2. integration: attitude rebuilt from the gyro rates alone, by quaternion
    integration and by (wrong) "add up the Euler angles" integration;
 3. integration: battery mAh from the current, against the autopilot's count;
 4. frames: latitude/longitude -> metres north/east, against the autopilot's
    LOCAL_POSITION_NED, with three different Earth radii.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "rotations"))
import rotlib as rl                                            # noqa: E402

R_ARDUPILOT = 6378100.0      # AP_Math/definitions.h RADIUS_OF_EARTH
R_PX4 = 6371000.0            # lib/geo/geo.h CONSTANTS_RADIUS_OF_EARTH
WGS84_A, WGS84_E2 = 6378137.0, 6.69437999014e-3


def load(folder, name):
    return np.genfromtxt(os.path.join(folder, name), delimiter=",",
                         names=True)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def check_euler(att):
    q = np.column_stack([att["qw"], att["qx"], att["qy"], att["qz"]])
    ours = np.array([rl.q_to_euler(qi) for qi in q])
    ap = np.column_stack([att["roll"], att["pitch"], att["yaw"]])
    err = np.degrees(np.abs(wrap(ours - ap)))
    print("1. quaternion -> Euler, ours vs ArduPilot "
          f"({len(q)} samples): max difference {err.max():.5f} deg")
    print(f"   largest angles in the flight: roll "
          f"{np.degrees(np.abs(ap[:, 0])).max():.1f}, pitch "
          f"{np.degrees(np.abs(ap[:, 1])).max():.1f} deg")
    return ours, ap


def find_resets(att, min_deg=0.3):
    """Attitude jumps the gyros did not see: estimator (EKF) corrections."""
    t = att["t_s"]
    w = np.column_stack([att["p"], att["q"], att["r"]])
    q = np.column_stack([att["qw"], att["qx"], att["qy"], att["qz"]])
    jumps = []
    for k in range(1, len(t)):
        _, ang = rl.q_to_axis_angle(rl.q_mul(rl.q_conj(q[k - 1]), q[k]))
        gyro = np.linalg.norm(0.5 * (w[k] + w[k - 1])) * (t[k] - t[k - 1])
        if abs(ang - gyro) > np.radians(min_deg):
            jumps.append((t[k], np.degrees(ang)))
    return jumps


def gyro_integration(att, t_start):
    """Rebuild attitude from body rates p, q, r only (dead reckoning)."""
    keep = att["t_s"] >= t_start
    t = att["t_s"][keep]
    w = np.column_stack([att["p"], att["q"], att["r"]])[keep]
    q_ap = np.column_stack([att["qw"], att["qx"], att["qy"], att["qz"]])[keep]
    q = q_ap[0].copy()
    e_naive = np.array(rl.q_to_euler(q))
    err_q, err_naive = [0.0], [0.0]
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        w_mid = 0.5 * (w[k - 1] + w[k])
        q = rl.q_integrate(q, w_mid, dt)              # correct: quaternion
        e_naive = e_naive + w_mid * dt                # wrong: Euler += pqr dt
        e_true = np.array(rl.q_to_euler(q_ap[k]))
        e_q = np.array(rl.q_to_euler(q))
        err_q.append(np.degrees(np.abs(wrap(e_q - e_true))).max())
        err_naive.append(np.degrees(np.abs(wrap(e_naive - e_true))).max())
    print(f"2. attitude from gyro rates only, from t = {t[0]:.1f} s for "
          f"{t[-1] - t[0]:.0f} s at {1 / np.median(np.diff(t)):.0f} Hz:\n"
          f"   worst error quaternion {max(err_q):.2f} deg, "
          f"naive Euler sum {max(err_naive):.2f} deg")
    return t, np.array(err_q), np.array(err_naive)


def integrate_current(bat):
    t, i_A = bat["t_s"], bat["current_A"]
    mAh = np.concatenate([[0], np.cumsum(0.5 * (i_A[1:] + i_A[:-1])
                                         * np.diff(t))]) / 3.6
    ap = bat["consumed_mAh"]
    ok = ~np.isnan(ap)
    print(f"3. battery: trapezoid integral of current = {mAh[-1]:.0f} mAh, "
          f"autopilot's own count = {ap[ok][-1]:.0f} mAh; "
          f"peak current {i_A.max():.1f} A")
    return t, mAh, ap


def meridian_radius(lat):
    s2 = math.sin(math.radians(lat)) ** 2
    return WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s2) ** 1.5


def prime_vertical_radius(lat):
    return WGS84_A / math.sqrt(1 - WGS84_E2 * math.sin(math.radians(lat)) ** 2)


def check_frames(pos, origin):
    lat0, lon0 = origin
    dlat = np.radians(pos["lat"] - lat0)
    dlon = np.radians(pos["lon"] - lon0)
    c = math.cos(math.radians(lat0))
    print("4. lat/lon -> north/east vs LOCAL_POSITION_NED "
          f"(max distance {np.hypot(pos['x'], pos['y']).max():.1f} m):")
    out = {}
    for name, rn, re_ in [("ArduPilot sphere 6,378,100 m", R_ARDUPILOT,
                           R_ARDUPILOT),
                          ("PX4 sphere 6,371,000 m", R_PX4, R_PX4),
                          ("WGS84 local radii", meridian_radius(lat0),
                           prime_vertical_radius(lat0))]:
        n = dlat * rn
        e = dlon * re_ * c
        err = np.hypot(n - pos["x"], e - pos["y"])
        out[name] = err
        print(f"   {name:30s} max error {err.max() * 100:6.2f} cm")
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "sample_run")
    att = load(folder, "attitude.csv")
    pos = load(folder, "position.csv")
    bat = load(folder, "battery.csv")
    origin = [float(v) for v in
              open(os.path.join(folder, "origin.txt")).read().split(",")[:2]]
    check_euler(att)
    for tj, deg in find_resets(att):
        print(f"   estimator reset at t = {tj:.2f} s: attitude jumped "
              f"{deg:.1f} deg with no gyro rotation")
    t_arm = bat["t_s"][np.argmax(bat["current_A"] > 0)]
    gyro_integration(att, t_arm)
    integrate_current(bat)
    check_frames(pos, origin)


if __name__ == "__main__":
    main()
