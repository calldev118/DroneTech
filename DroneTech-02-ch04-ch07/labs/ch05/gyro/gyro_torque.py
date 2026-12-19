"""Reaction torque and gyroscopic torque of RD-2's propellers (book Chapter 5, section 5.4).

  python3 gyro_torque.py

1. Estimate the moment ratio c = Q / T of a 10-inch propeller from momentum theory.
2. Yaw authority from reaction torque, compared with roll authority.
3. Angular momentum of a spinning propeller and the gyroscopic torque in a fast pitch.
4. The short "kick" of reaction torque while a motor speeds up.
5. Why a helicopter needs a tail rotor (round numbers).
"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import rd2  # noqa: E402

T_H = rd2.hover_thrust_per_motor()
RPM_H = rd2.hover_rpm()
W_H = RPM_H * 2 * math.pi / 60                         # rad/s
I_PROP = rd2.PROP_MASS * rd2.PROP_D ** 2 / 12          # thin rod about its centre
I_BELL = 0.030 * 0.014 ** 2                            # outrunner bell: about 30 g at 14 mm
I_ROT = I_PROP + I_BELL


def moment_ratio():
    p_ideal = rd2.ideal_power(T_H)
    p_shaft = p_ideal / rd2.FM
    q = p_shaft / W_H
    return p_ideal, p_shaft, q, q / T_H


if __name__ == "__main__":
    p_ideal, p_shaft, q, c = moment_ratio()
    print(f"1. Hover: thrust {T_H:.2f} N per motor at {RPM_H:.0f} rpm = {W_H:.1f} rad/s")
    print(f"   ideal power {p_ideal:.2f} W, shaft power (FM {rd2.FM}) {p_shaft:.2f} W")
    print(f"   torque Q = P / omega = {q:.4f} N m  ->  c = Q / T = {c:.4f} m")
    print("   (PX4 CA_ROTOR_KM default 0.05; PX4 SIH defaults Q_MAX / T_MAX = 0.1 / 5 = 0.02)")

    s = rd2.S
    dT = T_H                                   # change each motor by up to a full hover thrust
    roll = 4 * dT * s
    yaw = 4 * dT * c
    print(f"\n2. Each motor changed by {dT:.2f} N: roll torque {roll:.2f} N m, yaw torque "
          f"{yaw:.3f} N m -> yaw is {roll / yaw:.0f} times weaker")
    yaw_05 = 4 * dT * 0.05
    print(f"   (with PX4's default c = 0.05 the mixer would expect {yaw_05:.3f} N m: "
          f"{yaw_05 / yaw:.1f} times too much)")

    H = I_ROT * W_H
    print(f"\n3. Propeller {I_PROP:.2e} + bell {I_BELL:.1e} = {I_ROT:.2e} kg m^2; "
          f"angular momentum H = {H:.4f} N m s")
    for rate_dps in (30, 100, 200, 400):
        tau = H * math.radians(rate_dps)
        print(f"   pitch rate {rate_dps:3d} deg/s -> gyroscopic torque {tau:.3f} N m per propeller "
              f"(roll axis); {tau / roll * 100:4.1f} % of full roll torque")
    print("   Two propellers spin each way, so in a quad the four gyroscopic torques cancel.")

    print("\n4. Reaction 'kick' while a motor speeds up (I dOmega/dt):")
    for d_rpm, dt in ((1000, 0.05), (2000, 0.05), (2000, 0.10)):
        kick = I_ROT * d_rpm * 2 * math.pi / 60 / dt
        print(f"   +{d_rpm} rpm in {dt * 1000:.0f} ms -> {kick:.3f} N m "
              f"({kick / q:.1f} times the steady hover torque of one motor)")

    print("\n5. A helicopter (round numbers): 1,000 kW to a main rotor at 300 rpm, tail 7.5 m")
    Q = 1.0e6 / (300 * 2 * math.pi / 60)
    print(f"   main rotor torque {Q / 1000:.1f} kN m -> tail rotor must push "
          f"{Q / 7.5 / 1000:.2f} kN ({Q / 7.5 / 9.81:.0f} kgf)")
