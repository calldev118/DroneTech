"""RD-2 numbers shared by the Chapter 5 labs (source: design/reference-drones.md).

Every value is either from the design log (Ch 1-4) or marked as an assumption
that a later chapter measures. Import with:
    import sys, pathlib; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
    import rd2
"""
import math

G = 9.80665                    # standard gravity, m/s^2
RHO0 = 1.225                   # ISA sea-level air density, kg/m^3

MASS = 1.762                   # all-up mass with payload, kg (Ch 1 mass budget)
ARM = 0.225                    # centre to motor, m (450 mm frame)
S = ARM * math.cos(math.radians(45))      # 0.159 m: motor offset along x and y
PROP_D = 0.254                 # 10-inch propeller diameter, m
PROP_R = PROP_D / 2
PROP_MASS = 0.013              # one propeller, kg
DISK_A = math.pi * PROP_R ** 2             # 0.0507 m^2 per rotor
K_RPM = 1.193e-7               # thrust = K_RPM * rpm^2 at sea level (Ch 3 practice fit)
FM = 0.65                      # figure of merit (Ch 1 assumption, measured Ch 14)
ETA_ME = 0.80                  # motor + ESC efficiency (Ch 1 assumption)
KV = 900                       # motor velocity constant, rpm/V
V_BATT = 14.8                  # 4S nominal, V
E_BATT_WH = 74.0               # 4S 5000 mAh
USABLE = 0.80                  # fraction of the pack we allow ourselves to use
BATT_MASS = 0.520
RPM_MAX = 8900                 # assumed full-throttle rpm on 4S (Ch 14 thrust stand)
CDA = 0.05                     # drag area C_D*A, m^2 (Ch 4 estimate)


def hover_thrust_per_motor(mass=MASS, g=G):
    return mass * g / 4


def hover_rpm(thrust=None, sigma=1.0):
    """rpm needed for a thrust; sigma = rho / rho0 (thrust at fixed rpm is proportional to rho)."""
    thrust = hover_thrust_per_motor() if thrust is None else thrust
    return math.sqrt(thrust / (K_RPM * sigma))


def ideal_power(thrust, rho=RHO0, area=DISK_A):
    """Momentum-theory (actuator disk) power for one rotor in hover, W."""
    return thrust ** 1.5 / math.sqrt(2 * rho * area)


def induced_velocity(thrust, rho=RHO0, area=DISK_A):
    return math.sqrt(thrust / (2 * rho * area))
