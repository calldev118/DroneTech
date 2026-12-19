"""RD-3Q: RD-3 turned into a quadplane. The numbers every Chapter 37 lab shares.

RD-3 version 2 (labs/ch36/rd3.py, 3.188 kg) gets a lift system: two carbon booms under the
wing, each carrying a lift motor in front of the wing and one behind it. The four lift
propellers are APC Thin Electric 13 x 6.5, the largest propeller with measured static data
in Chapter 7's UIUC files. Their discs clear the wing by 20 mm in front and behind, so the
downwash in hover does not push down on the wing; the front discs clear the cruise
propeller sideways.

Masses marked ASSUMED are typical catalogue values for parts of this size; the real parts
are chosen and weighed in Chapter 39. Axes as in rd3.py: x backwards from the wing's
leading edge, y to the right, z up (metres).
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for _ch in ("ch36", "ch07", "ch13", "ch12"):
    sys.path.insert(0, str(ROOT / "labs" / _ch))
import rd3                                           # noqa: E402  RD-3 v2 (Ch 36)
import rotor                                         # noqa: E402  propeller data (Ch 7)
import motor as M                                    # noqa: E402  motor model (Ch 13)
import battery as BT                                 # noqa: E402  cells (Ch 12)

G, RHO0 = rd3.G, rd3.RHO0
CG = rd3.CG_NOM                                      # 0.076 m, nominal CG (R36)

# ------------------------------------------------------------------ lift propellers
LIFT_PROP = "apce_13x65"                             # APC E 13 x 6.5 (UIUC static data)
D_LIFT = rotor.diameter(LIFT_PROP)                   # 0.330 m
R_LIFT = D_LIFT / 2
CLEAR = 0.02                                         # m, disc edge to wing edge
# front and rear motors the same distance from the CG, so each pair shares the load equally;
# the rear disc must clear the trailing edge: CG + d - R >= C + CLEAR
D_ARM_MIN = rd3.C + CLEAR - CG + R_LIFT              # 0.359 m
D_ARM = 0.37                                         # m, CG to each motor along x
X_FRONT, X_REAR = CG - D_ARM, CG + D_ARM             # -0.294 m and +0.446 m
Y_BOOM = 0.40                                        # m, inboard of the ailerons (50 %)
R_CRUISE = 12 * 0.0254 / 2                           # cruise propeller radius (R33)
Z_BOOM = -0.04                                       # boom centre below the wing plane

# boom: roll-wrapped carbon tube 20 x 18 mm (ASSUMED E 90 GPa, 1,550 kg/m^3)
BOOM_OD, BOOM_ID, BOOM_E, BOOM_RHO = 0.020, 0.018, 90e9, 1550.0
BOOM_L = 0.80
BOOM_KG_M = BOOM_RHO * math.pi / 4 * (BOOM_OD ** 2 - BOOM_ID ** 2)    # 0.0925 kg/m

# ------------------------------------------------------------------ lift motor (ASSUMED)
# A 35 mm-stator class outrunner, 100 g. Its constants are typical of the class: 0.075 ohm and
# 0.6 A for a 580 KV winding, rewound for other KV as Chapter 13 does (R ~ 1/KV^2,
# Io ~ KV^1.4). Lab 37.2 picks 800 KV: the lowest that keeps T/W >= 1.8 at 20 % charge.
def lift_motor_for(kv, mass=0.100):
    f = kv / 580.0
    return dict(kv=kv, rm=round(0.075 / f ** 2, 4), io=round(0.6 * f ** 1.4, 3), v_io=10.0,
                pole_pairs=7, mass=mass)


LIFT_MOTOR = lift_motor_for(800)


def lift_motor(d=None):
    d = d or LIFT_MOTOR
    return M.Motor(d["kv"], d["rm"], d["io"], d["v_io"], pole_pairs=d["pole_pairs"],
                   mass=d["mass"], name=f"35-class {d['kv']} KV lift motor (ASSUMED)")


# ------------------------------------------------------------------ the added parts
# (name, kg, x, y, z, rod length along x)
LIFT_PARTS = []
for _x, _w in ((X_FRONT, "front"), (X_REAR, "rear")):
    for _y, _s in ((-Y_BOOM, "left"), (Y_BOOM, "right")):
        LIFT_PARTS += [
            (f"lift motor {_w} {_s}", LIFT_MOTOR["mass"], _x, _y, 0.0, 0.0),
            (f"lift prop {_w} {_s}", 0.025, _x, _y, 0.03, 0.0),          # ASSUMED
            (f"lift ESC {_w} {_s}", 0.020, _x + (0.06 if _x < CG else -0.06), _y,
             Z_BOOM, 0.0),                                               # 35 A, ASSUMED
            (f"landing leg {_w} {_s}", 0.015, _x, _y, -0.10, 0.0),        # ASSUMED
        ]
for _y, _s in ((-Y_BOOM, "left"), (Y_BOOM, "right")):
    LIFT_PARTS += [
        (f"boom {_s}", BOOM_KG_M * BOOM_L, CG, _y, Z_BOOM, BOOM_L),
        (f"boom mount {_s}", 0.030, 0.0625, _y, -0.02, 0.0),             # ASSUMED
        (f"lift wiring {_s}", 0.055, CG, _y / 2, 0.0, 0.0),              # Lab 37.2
    ]
PARTS = rd3.PARTS + LIFT_PARTS
BATTERY = rd3.BATTERY                                 # three 4S1P P45B packs (R65)


def lift_mass():
    return sum(p[1] for p in LIFT_PARTS)


def mass(parts=None):
    parts = PARTS if parts is None else parts
    return sum(p[1] for p in parts) + BATTERY[1]


def battery_x(cg=CG, parts=None):
    parts = PARTS if parts is None else parts
    m = mass(parts)
    return (cg * m - sum(p[1] * p[2] for p in parts)) / BATTERY[1]


def inertia(cg=CG, parts=None):
    """Ixx, Iyy, Izz (kg m^2) about the CG, by rd3.py's method with any parts list."""
    parts = PARTS if parts is None else parts
    items = parts + [(BATTERY[0], BATTERY[1], battery_x(cg, parts), 0.0, 0.0, 0.0)]
    ixx = iyy = izz = 0.0
    for name, m, x, y, z, L in items:
        dx, dz = x - cg, z
        if name.startswith("wing ("):
            ixx += m * rd3.B ** 2 / 12 + m * dz * dz
            izz += m * rd3.B ** 2 / 12 + m * dx * dx
            iyy += m * rd3.C ** 2 / 12 + m * (dx * dx + dz * dz)
            continue
        rod = m * L * L / 12
        ixx += m * (y * y + dz * dz)
        iyy += m * (dx * dx + dz * dz) + rod
        izz += m * (dx * dx + y * y) + rod
    return ixx, iyy, izz


# ------------------------------------------------------------------ battery (R65)
CELL = BT.P45B
PACK_S, PACK_P = 4, 3
R_CELL = 0.009 + 0.003                               # ohm, Ch 14's P45B model (ASSUMED there)
R_PACK = PACK_S / PACK_P * R_CELL                    # 0.016 ohm
R_PATH = 0.006                                       # ohm, XT60s, leads to the booms (Lab 37.2)
E_WH = 3 * 64.8                                      # 194.4 Wh
RESERVE = 0.20


_OCV = np.loadtxt(ROOT / "labs" / "ch12" / "results" / "ocv_nmc.csv", delimiter=",", skiprows=1)
_OCV = _OCV[np.argsort(_OCV[:, 0])]


def v_ocv(soc=0.5):
    """4S open-circuit voltage: Ch 14's Li-ion OCV shape (Chen 2020 cell, run in Ch 12)."""
    return PACK_S * float(np.interp(min(max(soc, 0.0), 1.0), _OCV[:, 0], _OCV[:, 1]))


# ------------------------------------------------------------------ cruise drag of the lift system
# Extra parasite drag as an area D/q (m^2), each item an estimate (ASSUMED) to be measured in
# flight (Chapter 40): motor bells as short cylinders, CD 0.5 on 42 x 30 mm; stopped
# propellers, a time average of blades edge-on and broadside at their 12 deg pitch; booms by
# skin friction (Cf 0.006 x form 1.1) on 2 x pi x 0.020 x 0.80 m^2; mounts and legs.
DRAG_ITEMS = [
    ("4 motor bells", 4 * 0.5 * 0.042 * 0.030),
    ("4 stopped propellers", 4 * 0.0005),
    ("2 booms", 2 * 0.006 * 1.1 * math.pi * BOOM_OD * BOOM_L),
    ("mounts, legs, gaps", 0.0006),
]
DCD0 = sum(a for _, a in DRAG_ITEMS) / rd3.S
CD0_Q = rd3.CD0 + DCD0


if __name__ == "__main__":
    print(f"lift system {lift_mass() * 1000:.0f} g; RD-3Q {mass():.3f} kg "
          f"(RD-3 v2 {rd3.mass():.3f} kg)")
    print(f"arms: d_min {D_ARM_MIN * 1000:.0f} mm, d {D_ARM * 1000:.0f} mm; "
          f"front {X_FRONT * 1000:+.0f} mm, rear {X_REAR * 1000:+.0f} mm")
    print(f"battery at {battery_x() * 1000:+.0f} mm (v2 {rd3.battery_x() * 1000:+.0f} mm)")
    print("inertia", [round(i, 4) for i in inertia()], "v2", [round(i, 4) for i in rd3.inertia()])
    print(f"extra CD0 {DCD0:.4f} -> {CD0_Q:.4f}")
