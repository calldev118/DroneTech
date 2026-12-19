"""Shared numbers for Chapter 8: RD-2 and RD-3 as flying machines.

Every program in labs/ch08 imports this file. RD-2's rotor data come from
Chapter 7 (labs/ch07/rotor.py, UIUC measurements of the APC 10 x 4.7); RD-3's
wing and drag polar come from Chapter 6. RD-3's tail, fuselage and parts list
are this chapter's provisional layout (Chapter 10 details them).
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch07"))
import rotor  # noqa: E402  (Chapter 7: measured propeller data)

G = 9.807                   # m/s^2 (as in Chapters 1, 5 and 7)
RHO0 = 1.225                # kg/m^3, ISA sea level


def density(alt_m=0.0, t_c=None):
    """Air density from the ISA pressure at alt_m and an actual temperature t_c (deg C).

    With t_c None the ISA temperature is used (Chapter 5, Section 5.6)."""
    t_isa = 288.15 - 0.0065 * alt_m
    p = 101325.0 * (t_isa / 288.15) ** 5.2559
    t = t_isa if t_c is None else t_c + 273.15
    return p / (287.05 * t)


# ============================================================== RD-2 (quad)
RD2_MASS = 1.762            # kg (mass budget v1)
RD2_W = RD2_MASS * G        # 17.28 N
RD2_ARM_S = 0.159           # m, motor offset from the roll and pitch axes (Ch 4)
RD2_IXX, RD2_IYY, RD2_IZZ = 0.01395, 0.01646, 0.02312   # kg m^2 (Ch 5)
RD2_C = 0.0163              # m, yaw moment ratio Q/T (Ch 7)
RD2_F = 0.05                # m^2, drag area C_D A of the body (Ch 4 estimate)
RD2_KAPPA = 1.15            # induced power factor (real rotor / ideal)
RD2_ETA_ME = 0.80           # motor + ESC efficiency (Ch 1)
RD2_E_USABLE = 74.0 * 0.80  # Wh, 80 % of the 4S 5000 mAh pack
RD2_A = rotor.RD2_A         # disk area of one rotor, m^2
RD2_R = rotor.RD2_R


def rd2_hover_measured(mass=RD2_MASS, rho=RHO0):
    """Per-rotor rpm and shaft power in hover from the measured propeller data."""
    t = mass * G / 4
    rpm = rotor.rpm_for_thrust(rotor.PROP, t, rho=rho)
    _, p = rotor.thrust_power(rotor.PROP, rpm, rho=rho)
    return rpm, p


# ============================================================ RD-3 (fixed wing)
RD3_MASS = 3.5              # kg (Ch 1)
RD3_W = RD3_MASS * G        # 34.32 N
RD3_S = 0.50                # m^2 wing area (2.0 m x 0.25 m, Ch 6)
RD3_B = 2.0                 # m span
RD3_C = 0.25                # m chord (= mean aerodynamic chord, rectangular wing)
RD3_AR = RD3_B ** 2 / RD3_S                  # 8
RD3_CD0 = 0.027             # zero-lift drag coefficient (Ch 6 build-up)
RD3_K = 0.0468              # induced drag factor 1/(pi AR e), e = 0.85 (Ch 6)
RD3_CLMAX = 0.9 * 1.34      # whole wing: 0.9 x the SD7037 airfoil maximum, 1.206 (Ch 6)
RD3_A_W = 4.74              # wing lift slope per radian (lifting line, Ch 6)
RD3_ALPHA0 = -3.2           # deg, SD7037 zero-lift angle (Ch 6)
RD3_CM_AC = -0.080          # wing pitching moment about its aerodynamic centre (SD7037)
RD3_H_AC = 0.25             # wing aerodynamic centre, fraction of the chord
RD3_ETA_P = 0.73            # propeller efficiency, 12 x 8 class (Ch 7)
RD3_ETA_ME = 0.85           # motor + ESC efficiency (Ch 7)
RD3_E_USABLE = 148.0 * 0.80  # Wh, 80 % of 4S 10,000 mAh
RD3_P_SHAFT_MAX = 226.0     # W, 12 x 8 at 7,000 rpm, static (Ch 7); motor sized in Ch 14

# Horizontal tail (provisional layout, this chapter)
RD3_LT = 0.80               # m, wing aerodynamic centre to tail aerodynamic centre
RD3_VH = 0.45               # horizontal tail volume coefficient S_t l_t / (S c)
RD3_ST = RD3_VH * RD3_S * RD3_C / RD3_LT     # 0.0703 m^2
RD3_BT = 0.50               # m tail span
RD3_ART = RD3_BT ** 2 / RD3_ST              # 3.56
RD3_ETA_T = 0.90            # dynamic pressure ratio at the tail
RD3_TAU = 0.50              # elevator effectiveness (elevator 30 % of the tail chord)
RD3_DH_FUS = -0.03          # neutral point shift from the fuselage (fraction of chord)
# Vertical tail
RD3_VV = 0.030              # vertical tail volume coefficient S_v l_v / (S b)
RD3_SV = RD3_VV * RD3_S * RD3_B / RD3_LT    # 0.0375 m^2


def tail_slope(ar):
    """Lift slope (per radian) of a low-aspect-ratio surface (Helmbold's formula)."""
    return 2 * math.pi * ar / (2 + math.sqrt(4 + ar ** 2))


RD3_A_T = tail_slope(RD3_ART)                # 3.68 per radian
RD3_DEDA = 2 * RD3_A_W / (math.pi * RD3_AR)  # downwash gradient, 0.377


def rd3_cl(v, rho=RHO0, w=RD3_W):
    return 2 * w / (rho * v ** 2 * RD3_S)


def rd3_cd(cl):
    return RD3_CD0 + RD3_K * cl ** 2


# RD-3 parts list: (name, mass kg, x m behind the wing leading edge, length of a
# part treated as a uniform rod or 0). The battery position is solved for.
RD3_PARTS = [
    ("motor, propeller, mount", 0.20, -0.42, 0.0),
    ("ESC", 0.05, -0.30, 0.0),
    ("autopilot, GPS, radio", 0.12, -0.05, 0.0),
    ("mapping camera", 0.27, 0.05, 0.0),
    ("fuselage pod", 0.55, -0.08, 0.75),
    ("wing", 0.90, 0.11, 0.25),
    ("wing servos", 0.04, 0.15, 0.0),
    ("tail boom", 0.10, 0.60, 0.70),
    ("horizontal tail + servo", 0.12, 0.89, 0.14),
    ("vertical tail + servo", 0.08, 0.90, 0.0),
    ("wiring, skid, pitot", 0.17, 0.00, 0.0),
]
RD3_BATTERY = 0.90          # kg, 4S 10,000 mAh
