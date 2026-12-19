"""Shared numbers for Chapter 6: air properties, RD-2's propeller and RD-3's wing.

Every lab program in labs/ch06 imports this file, so a change here (a new
wing chord, a different cruise speed) flows through all the examples.
"""
import math

G = 9.80665                 # m/s^2
RHO0 = 1.225                # kg/m^3, ISA sea level
T0 = 288.15                 # K, ISA sea level
R_AIR = 287.05              # J/(kg K)
RHO_WATER = 998.0           # kg/m^3 at 20 C


def mu_air(t_c):
    """Dynamic viscosity of air (Pa s) from Sutherland's law."""
    t = t_c + 273.15
    return 1.716e-5 * (t / 273.15) ** 1.5 * (273.15 + 110.4) / (t + 110.4)


def nu_air(t_c=15.0, rho=None):
    """Kinematic viscosity nu = mu / rho (m^2/s). Default: ISA sea level."""
    if rho is None:
        rho = 101325.0 / (R_AIR * (t_c + 273.15))
    return mu_air(t_c) / rho


def reynolds(v, length, nu=None):
    """Reynolds number V L / nu."""
    return v * length / (nu if nu is not None else nu_air())


# ---- RD-2 (quadcopter): one propeller blade section (for Ch 7) -------------
RD2_RPM_HOVER = 6017
RD2_PROP_R = 0.127          # m, 10-inch propeller
RD2_CHORD_75 = 0.020        # m, blade chord at 75 % radius (typical 10x4.5)

# ---- RD-3 (fixed wing) ------------------------------------------------------
RD3_MASS = 3.5              # kg (Ch 1)
RD3_SPAN = 2.0              # m
RD3_CHORD = 0.25            # m, rectangular wing for now
RD3_AREA = RD3_SPAN * RD3_CHORD          # 0.50 m^2
RD3_AR = RD3_SPAN ** 2 / RD3_AREA        # 8
RD3_V_CRUISE = 16.0         # m/s (Ch 1)
RD3_LD_CH1 = 12.0           # lift-to-drag ratio assumed in Ch 1
RD3_E = 0.85                # Oswald efficiency of the whole aircraft (estimate)
RD3_CD0 = 0.027             # zero-lift drag coefficient, built up in wing/wing.py


def rd3_weight():
    return RD3_MASS * G


def rd3_cl(v, rho=RHO0):
    """Lift coefficient needed for level flight at speed v."""
    return 2 * rd3_weight() / (rho * v ** 2 * RD3_AREA)


def rd3_stall_speed(cl_max, rho=RHO0):
    """True airspeed at which the wing reaches cl_max in level flight."""
    return math.sqrt(2 * rd3_weight() / (rho * RD3_AREA * cl_max))


if __name__ == "__main__":
    print(f"air at 15 C: mu {mu_air(15):.3e} Pa s, nu {nu_air(15):.3e} m^2/s")
    print(f"RD-3: S {RD3_AREA:.2f} m^2, AR {RD3_AR:.1f}, W {rd3_weight():.2f} N, "
          f"wing loading {rd3_weight() / RD3_AREA:.1f} N/m^2")
    print(f"RD-3 cruise {RD3_V_CRUISE} m/s: CL {rd3_cl(RD3_V_CRUISE):.3f}, "
          f"Re {reynolds(RD3_V_CRUISE, RD3_CHORD):,.0f}")
