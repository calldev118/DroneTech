"""RD-2's electrical numbers, shared by the Chapter 11 programs.

Everything here is either decided in Chapter 11 (the power tree, wires, connectors) or comes
from earlier chapters (battery, currents). Units: volts, amperes, ohms, metres, seconds, watts.
"""
import math

# ---- copper ----------------------------------------------------------------------------
RHO_CU = 1.724e-8        # ohm m at 20 degC (annealed copper, IACS)
ALPHA_CU = 0.00393       # 1/K, temperature coefficient of copper's resistance
MU0 = 4e-7 * math.pi     # H/m


def awg_diameter(n):
    """Diameter of the copper in American Wire Gauge n, in metres."""
    return 0.127e-3 * 92 ** ((36 - n) / 39)


def awg_area(n):
    return math.pi * awg_diameter(n) ** 2 / 4


def r_per_m(n, temp_c=20.0):
    """Resistance of one metre of AWG n copper at temp_c, ohms."""
    return RHO_CU * (1 + ALPHA_CU * (temp_c - 20)) / awg_area(n)


def pair_inductance(length, spacing, d_cu):
    """Loop inductance of two parallel wires (out and back), H: (mu0/pi) l acosh(s/d)."""
    return MU0 / math.pi * length * math.acosh(spacing / d_cu)


# ---- battery (Ch 1, 2, 5, 12) ----------------------------------------------------------
CELLS = 4
V_NOM = 3.7 * CELLS      # 14.8 V
V_FULL = 4.2 * CELLS     # 16.8 V
V_RTL = 3.5 * CELLS      # R14: return at 3.5 V/cell under load
V_LAND = 3.3 * CELLS     # R14: land at 3.3 V/cell under load
R_PACK = 0.020           # pack internal resistance, ohm (Ch 5)
CAP_AH = 5.0

# ---- currents from the battery (Ch 7, 10) ----------------------------------------------
I_HOVER = 12.4           # A, 184 W at 14.8 V (Ch 7, the Ch 10 mass)
I_FULL = 34.0            # A, full throttle, T/W 2
I_AVIONICS = 0.95        # A at 5.2 V, worst case of the 5 V budget below (about 0.2 A from the pack)

# ---- the power path, battery to ESC (Ch 11 decisions) -----------------------------------
# name, resistance in ohms (one way unless noted), carried by: "all" (battery current) or "esc"
R_CONTACT = 0.5e-3       # a good XT-type contact, ohm (assumed typical; measure your own)
PATH = [
    # (name, resistance, which current)
    ("Battery cells", R_PACK, "all"),
    ("Pack leads 12 AWG, 2 x 100 mm", 2 * 0.100 * r_per_m(12), "all"),
    ("XT60, 2 contacts", 2 * R_CONTACT, "all"),
    ("Power module (shunt + copper)", 1.0e-3, "all"),
    ("Leads to PDB 12 AWG, 2 x 60 mm", 2 * 0.060 * r_per_m(12), "all"),
    ("PDB copper", 0.3e-3, "all"),
    ("XT30 at arm root, 2 contacts", 2 * 1.0e-3, "esc"),
    ("ESC leads 18 AWG, 2 x 150 mm", 2 * 0.150 * r_per_m(18), "esc"),
]

# ---- 5 V avionics budget (typical / peak, A at 5 V; Ch 11 estimates, measure in Ch 39) ----
AVIONICS = [
    ("Flight controller (Pixhawk class)", 0.30, 0.35),
    ("GNSS + compass puck", 0.12, 0.15),
    ("Telemetry radio, 100 mW", 0.10, 0.25),
    ("RC receiver", 0.08, 0.10),
    ("Safety switch, buzzer, LEDs", 0.05, 0.10),
]
CAMERA_5V = 1.5          # A, camera on the second 5 V supply (BEC 2)

# ---- ESC (Ch 5, 13) ---------------------------------------------------------------------
PWM_HZ = 24e3            # ESC PWM frequency (24 kHz is a common default, Ch 13)
I_PHASE_HOVER = 6.3      # A, motor current in hover (Ch 5)
DUTY_HOVER = 0.49        # Ch 5: 7.3 V of 14.8 V
I_PHASE_FULL = 10.0      # A, about, at full throttle


def drop_table(i_batt, i_esc=None):
    """Voltage drop (out and back counted) along PATH. Returns list of (name, volts, watts)."""
    i_esc = i_batt / 4 if i_esc is None else i_esc
    out = []
    for name, r, which in PATH:
        i = i_batt if which == "all" else i_esc
        out.append((name, i * r, i * i * r))
    return out


if __name__ == "__main__":
    print("AWG  d_mm  area_mm2  mohm/m(20C)")
    for n in (10, 12, 14, 16, 18, 20, 22, 26, 28):
        print(f"{n:3d} {awg_diameter(n)*1e3:5.2f} {awg_area(n)*1e6:8.3f} {r_per_m(n)*1e3:10.2f}")
    for label, i in (("hover", I_HOVER), ("full", I_FULL)):
        rows = drop_table(i)
        print(f"\n{label}: {i} A from the battery")
        for name, v, p in rows:
            print(f"  {name:34s} {v*1e3:7.1f} mV {p:6.2f} W")
        print(f"  total drop {sum(r[1] for r in rows):.3f} V, loss {sum(r[2] for r in rows)*4/4:.2f} W "
              "(ESC rows are per ESC)")
