"""Vectors on a real drone (book Chapter 4, section 4.1).

  python3 vectors_demo.py

1. Wind triangle: which way must RD-2 point to fly due north in a crosswind?
2. Tilt to accelerate: thrust vector and tilt angle for a 2.5 m/s^2 push.
3. Dot product: head-wind and cross-wind parts of a wind.
4. Cross product: the torque of one motor on its arm.
5. Lever arm: how fast a GPS antenna moves when the drone only rotates.
Frames: NED for the world, FRD for the body (section 4.5).
"""
import numpy as np

G = 9.807                    # m/s^2
MASS_KG = 1.762              # RD-2 mass budget (Chapter 1)
ARM_M = 0.225                # RD-2 centre-to-motor distance


def wind_triangle(ground_ne, wind_ne):
    """Air velocity = ground velocity - wind velocity (all in N, E)."""
    air = np.asarray(ground_ne) - np.asarray(wind_ne)
    speed = np.linalg.norm(air)
    heading = np.degrees(np.arctan2(air[1], air[0])) % 360
    return air, speed, heading


def tilt_for_accel(accel_ned, mass=MASS_KG):
    """Thrust vector T from m a = T + m g  (g points down, +z in NED)."""
    T = mass * (np.asarray(accel_ned) - np.array([0, 0, G]))
    tilt = np.degrees(np.arccos(-T[2] / np.linalg.norm(T)))
    return T, np.linalg.norm(T), tilt


def main():
    np.set_printoptions(precision=3, suppress=True)

    print("1. Wind triangle")
    air, v, hdg = wind_triangle([8, 0], [0, 5])    # wind blows towards east
    print(f"   air velocity {air} m/s, airspeed {v:.2f} m/s, "
          f"heading {hdg:.1f} deg")

    print("2. Tilt to accelerate north at 2.5 m/s^2")
    T, Tm, tilt = tilt_for_accel([2.5, 0, 0])
    print(f"   T = {T} N, |T| = {Tm:.2f} N (hover {MASS_KG * G:.2f} N), "
          f"tilt {tilt:.1f} deg")

    print("3. Dot product: wind 6 m/s towards east, track 060 deg")
    track = np.array([np.cos(np.radians(60)), np.sin(np.radians(60))])
    wind = np.array([0.0, 6.0])
    along = wind @ track
    cross = np.linalg.norm(wind - along * track)
    print(f"   tail-wind {along:.2f} m/s, cross-wind {cross:.2f} m/s")

    print("4. Cross product: torque of the front-right motor (FRD)")
    s = ARM_M / np.sqrt(2)
    r = np.array([s, s, 0.0])                  # forward and right of centre
    F = np.array([0, 0, -MASS_KG * G / 4])     # thrust points up = -z
    tau = np.cross(r, F)
    print(f"   r = {r} m, F = {F} N, tau = r x F = {tau} N m")

    print("5. Lever arm: GPS antenna 0.10 m behind, 0.15 m above the IMU")
    r_ant = np.array([-0.10, 0.0, -0.15])
    for name, w_dps in [("yaw 90 deg/s", [0, 0, 90]),
                        ("roll 200 deg/s", [200, 0, 0])]:
        v = np.cross(np.radians(w_dps), r_ant)
        print(f"   {name:15s} antenna velocity {v} m/s "
              f"({np.linalg.norm(v):.3f} m/s)")


if __name__ == "__main__":
    main()
