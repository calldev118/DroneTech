"""Standard atmosphere, density altitude and what they do to RD-2 (book Chapter 5, section 5.6).

  python3 isa.py

ISA troposphere (0-11 km), the same model as ArduPilot (AP_Baro_atmosphere.cpp) and PX4:
    T = T0 - L h,   p = p0 (1 - L h / T0)^(g / (R L)),   rho = p / (R T)
On a real day the temperature differs from ISA; we keep the ISA pressure for the altitude
and use the real temperature (and humidity, if given) to get the real density.
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import rd2  # noqa: E402

T0, P0, L, R_AIR, R_VAP = 288.15, 101325.0, 0.0065, 287.053, 461.5
G = 9.80665
EXP = G / (R_AIR * L)                    # 5.2559
RHO0 = P0 / (R_AIR * T0)                 # 1.2250 kg/m^3


def isa(h):
    """Temperature (K), pressure (Pa), density (kg/m^3) of the standard atmosphere at h metres."""
    T = T0 - L * h
    p = P0 * (1 - L * h / T0) ** EXP
    return T, p, p / (R_AIR * T)


def p_sat(t_c):
    """Saturation vapour pressure over water, Pa (Tetens formula)."""
    return 610.78 * 10 ** (7.5 * t_c / (t_c + 237.3))


def density(h, t_c, rh=0.0):
    """Air density at elevation h (m), temperature t_c (deg C), relative humidity rh (0..1)."""
    _, p, _ = isa(h)
    T = t_c + 273.15
    pv = rh * p_sat(t_c)
    return (p - pv) / (R_AIR * T) + pv / (R_VAP * T)


def density_altitude(rho):
    """The ISA height that has this density."""
    return T0 / L * (1 - (rho / RHO0) ** (1 / (EXP - 1)))


def rd2_effects(sigma):
    """RD-2 hover changes for a density ratio sigma = rho / rho0 (Ch 1 power model)."""
    rpm = rd2.hover_rpm(sigma=sigma)
    p_elec = 4 * rd2.ideal_power(rd2.hover_thrust_per_motor(), rho=sigma * RHO0) / (rd2.FM * rd2.ETA_ME)
    minutes = rd2.E_BATT_WH * rd2.USABLE / p_elec * 60
    tw = 4 * rd2.K_RPM * sigma * rd2.RPM_MAX ** 2 / (rd2.MASS * G)
    return rpm, p_elec, minutes, tw


PLACES = [  # name, elevation m, temperature C, relative humidity
    ("ISA sea level", 0, 15, 0.0),
    ("Chennai, May afternoon", 6, 40, 0.55),
    ("Delhi, June afternoon", 216, 45, 0.20),
    ("Bengaluru, April", 920, 34, 0.30),
    ("R4 corner: 1,000 m, 40 C", 1000, 40, 0.0),
    ("Shimla, summer", 2276, 25, 0.50),
    ("Leh, summer day", 3500, 25, 0.20),
    ("Khardung La", 5359, 5, 0.30),
]

if __name__ == "__main__":
    print(f"ISA sea level: rho0 = {RHO0:.4f} kg/m^3, exponent g/(R L) = {EXP:.4f}")
    for h in (0, 1000, 2000, 3500, 5000, 8849, 11000):
        T, p, r = isa(h)
        print(f"  ISA {h:6d} m: T {T - 273.15:6.1f} C  p {p / 100:7.1f} hPa  rho {r:.4f}  "
              f"sigma {r / RHO0:.3f}")

    base = rd2_effects(1.0)
    print(f"\nRD-2 at ISA sea level: hover {base[0]:.0f} rpm, {base[1]:.1f} W, "
          f"{base[2]:.1f} min, thrust/weight {base[3]:.2f}")
    print(f"\n{'place':28s} {'rho':>6s} {'sigma':>6s} {'dens.alt':>9s} {'rpm':>6s} "
          f"{'power':>7s} {'minutes':>7s} {'T/W':>5s}")
    for name, h, t, rh in PLACES:
        r = density(h, t, rh)
        s = r / RHO0
        rpm, pw, mins, tw = rd2_effects(s)
        print(f"{name:28s} {r:6.3f} {s:6.3f} {density_altitude(r):7.0f} m {rpm:6.0f} "
              f"{pw:5.0f} W {mins:7.1f} {tw:5.2f}")

    r_dry = density(6, 40, 0.0)
    r_wet = density(6, 40, 0.55)
    print(f"\nHumidity at Chennai, 40 C: dry {r_dry:.4f}, 55 % RH {r_wet:.4f} kg/m^3 "
          f"({(r_wet / r_dry - 1) * 100:+.1f} %): humid air is LIGHTER")

    # R4 check: worst corner of the operating envelope
    worst = density(1000, 40) / RHO0
    rpm, pw, mins, tw = rd2_effects(worst)
    print(f"\nR4 check (1,000 m, 40 C): sigma {worst:.3f}; hover rpm {rpm:.0f} "
          f"({(rpm / base[0] - 1) * 100:+.1f} %), power {pw:.0f} W "
          f"({(pw / base[1] - 1) * 100:+.1f} %), endurance {mins:.1f} min, T/W {tw:.2f}")
    cold = density(0, 0) / RHO0
    print(f"Cold corner (0 m, 0 C): sigma {cold:.3f}; power {rd2_effects(cold)[1]:.0f} W "
          f"(battery chemistry, not air, is the problem there: Ch 12)")

    # Ingenuity on Mars: same thrust law T = k rho n^2 D^4 (Mars numbers as in Chapter 1)
    g_mars, rho_mars = 3.71, 0.017
    ratio = math.sqrt((g_mars / G) / (rho_mars / RHO0))
    print(f"\nIngenuity: on Mars the weight is {g_mars / G:.2f} of Earth's and the air {rho_mars / RHO0:.3f} "
          f"as dense, so the same rotor must spin {ratio:.1f} times faster than it would to hover on Earth.")
