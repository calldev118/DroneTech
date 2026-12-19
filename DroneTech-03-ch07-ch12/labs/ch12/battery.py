"""Shared battery numbers for Chapter 12. Every program in labs/ch12 imports this file.

Three kinds of number live here, and the comments say which is which:
  * datasheet values of real cells (Molicel INR-21700-P45B, LG INR21700 M50),
  * RD-2's pack and flight numbers from earlier chapters,
  * model parameters for a typical drone LiPo cell: the ones Lab 12.1 measures on your pack.
Units: volts, amperes, ampere-hours, ohms, seconds, kelvin or deg C (said each time), kg, W.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
DATA = HERE / "data"
R_GAS = 8.314            # J/(mol K)
K0 = 273.15

# ---- a typical drone LiPo cell: resting voltage (OCV) against state of charge ----------------
# The resting-voltage table that chargers, OSDs and pilots use for LiPo cells (LCO/graphite
# pouch cells). Real cells differ by a few tens of millivolts: Lab 12.1 measures your own.
LIPO_SOC = np.array([0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50,
                     55, 60, 65, 70, 75, 80, 85, 90, 95, 100]) / 100
LIPO_OCV = np.array([3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82, 3.84,
                     3.85, 3.87, 3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.20])


def lipo_ocv(soc):
    """Resting cell voltage at state of charge soc (0..1), clipped to the table."""
    return np.interp(np.clip(soc, 0, 1), LIPO_SOC, LIPO_OCV)


def lipo_soc(v_rest):
    """State of charge from a resting cell voltage (inverse of the table)."""
    return np.interp(v_rest, LIPO_OCV, LIPO_SOC)


# ---- the LiPo cell model (Thevenin, one RC pair; Section 12.2) ------------------------------
# A 5000 mAh drone cell. R0 is the instant ohmic part, R1 || C1 the slower part that
# builds up over tens of seconds. R0 + R1 = 5 mOhm, so a 4S pack is 16 mOhm at once
# (Chapter 2's figure) and 20 mOhm after a minute (Chapters 5 and 11). Lab 12.1 measures these.
LIPO = dict(
    name="LiPo 5000 mAh (typical drone cell)",
    q_ah=5.0,            # rated capacity
    v_nom=3.7,
    r0=4.0e-3,           # ohm at 25 C, 50 % SoC
    r1=1.0e-3,           # ohm
    tau1=15.0,           # s, R1 C1
    v_max=4.20, v_min=3.0, v_storage=3.85,
    mass=0.130,          # kg per cell (520 g pack / 4)
    ocv=lipo_ocv,
)

# Resistance rises in the cold. Arrhenius law R(T) = R(25) exp(Ea/R (1/T - 1/T25)), with Ea
# chosen so that R doubles between 25 C and 0 C (the assumption of Chapter 11; check it in
# Lab 12.1 with a pack from the fridge at about 5 C).
EA = R_GAS * math.log(2) / (1 / K0 - 1 / (K0 + 25))      # about 18.8 kJ/mol


def r_temp_factor(t_c):
    return math.exp(EA / R_GAS * (1 / (K0 + t_c) - 1 / (K0 + 25)))


def r_soc_factor(soc):
    """Resistance also rises near empty (shape typical of LiPo cells; Lab 12.1 shows yours)."""
    return 1 + 0.5 * np.exp(-np.clip(soc, 0, 1) / 0.10)


# Capacity you can take out at about 1C, against temperature: the Molicel P45B datasheet's
# guaranteed minimums at 4.5 A (Section 5.2), as a fraction of its 23 C value (4.20 Ah).
# A warm cell gives a few per cent more (4.35 Ah at 45 C); we do not count on that.
CAP_T = np.array([-30, -20, 0, 23])
CAP_F = np.array([3.51, 3.60, 3.85, 4.20]) / 4.20


def cap_temp_factor(t_c):
    return float(np.interp(t_c, CAP_T, CAP_F))


# ---- real cells: datasheet values ----------------------------------------------------------
# Molicel INR-21700-P45B, cell specification INR21700P45B-01 ver. 0.2
P45B = dict(name="Molicel P45B (21700)", q_ah=4.5, q_min_ah=4.35, v_nom=3.6, v_max=4.20,
            v_min=2.5, i_max=45.0, i_charge_max=9.0, mass=0.070, ac_ir=8e-3,
            cycles=[(4.5, 0.80), (10.0, 0.75), (20.0, 0.70)],     # (A, capacity after 500)
            cap_at=[(0.9, 4.35), (4.5, 4.20), (10, 4.15), (20, 4.10)])
# LG INR21700 M50, product specification LRB-PS-CY18.2Wh-M50 (2016)
M50 = dict(name="LG M50 (21700)", q_ah=4.85, e_wh=18.2, v_nom=3.63, v_max=4.20, v_min=2.5,
           i_max=7.275, i_max_cold=1.455, i_charge_max=3.395, mass=0.068, dc_ir=30e-3,
           cycles=[(0.5 * 4.85, 0.80)])

# ---- chemistries: typical cell-level numbers (Section 12.1; ranges, not guarantees) ----------
# (name, nominal V, full V, empty V, storage V, Wh/kg cell, W/kg cell, cycles to 80 %)
CHEMISTRIES = [
    ("LiPo (LCO, pouch)",  3.7, 4.20, 3.0, 3.80, (150, 200), (2000, 8000), (300, 500)),
    ("LiHV (LCO, pouch)",  3.8, 4.35, 3.0, 3.85, (160, 220), (2000, 8000), (200, 400)),
    ("Li-ion NMC/NCA (21700)", 3.6, 4.20, 2.5, 3.60, (230, 270), (500, 2500), (500, 1000)),
    ("LiFePO4 (LFP)",      3.2, 3.60, 2.5, 3.30, (110, 160), (500, 3000), (2000, 4000)),
]

# ---- RD-2 (Chapters 1, 5, 7, 8, 10, 11) ------------------------------------------------------
RD2_CELLS = 4
RD2_PACK_KG = 0.520            # 4S 5000 mAh LiPo (mass budget, Ch 1)
RD2_PACK_WH = 74.0             # 4 x 3.7 V x 5 Ah
RD2_MASS = 1.7766              # kg, CAD v2 (Ch 10)
RD2_P_HOVER = 186.4            # W from the battery in hover at 1,777 g (Ch 10, from Ch 7 data)
RD2_I_FULL = 34.0              # A, full throttle (Ch 7, 11)
RD2_R_PATH = 0.0034            # ohm, pack leads + XT60 + power module, out and back (Ch 11)
RD2_RTL_V, RD2_LAND_V = 3.5, 3.3     # R14: per cell, under load
RD2_USABLE = 0.80              # fraction of the pack earlier chapters assumed usable

# Pack box for heat (Ch 5): 155 x 48 x 35 mm, c = 1000 J/(kg K), h = 25 W/(m^2 K) in the downwash
PACK_AREA = 2 * (0.155 * 0.048 + 0.155 * 0.035 + 0.048 * 0.035)
PACK_C = 1000.0
H_DOWNWASH, H_STILL = 25.0, 8.0

# ---- air travel (IATA, Section 12.9) -----------------------------------------------------------
WH_CARRY = 100.0               # up to here: carry-on, no approval
WH_APPROVAL = 160.0            # 100-160 Wh: airline approval, at most two spares; above: not on
                               # passenger aircraft


def pack(cell, s, p):
    """Series-parallel pack sums: voltage, capacity, energy, resistance and cell mass."""
    v = s * cell["v_nom"]
    q = p * cell["q_ah"]
    if "r0" in cell:
        r_cell = cell["r0"] + cell["r1"]          # our model cell
    else:
        r_cell = cell.get("dc_ir", cell.get("ac_ir"))   # datasheet figure
    return dict(v=v, q=q, wh=v * q, r=s / p * r_cell, cell_kg=s * p * cell["mass"])


def labs_path(chapter):
    """Put another chapter's lab folder on the import path (for Ch 8's performance model)."""
    sys.path.insert(0, str(HERE.parent / chapter))
