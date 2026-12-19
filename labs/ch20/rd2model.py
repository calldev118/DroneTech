"""RD-2 v3 as a flying machine: every number the Chapter 20 simulator needs, in one place.

Where the numbers come from (and how sure we are):
  * mass and inertia: Chapter 10's CAD parts list (labs/ch10/mass/rd2_mass.json) with the
    4S 5,000 mAh LiPo replaced by Chapter 14's two 4S1P Molicel P45B packs (R71, 641 g with
    the parallel lead). The packs sit side by side on the same tray; the tray slides until the
    centre of gravity is over the centre again (as Chapter 10 did).        -> computed
  * rotor: Chapter 7's measured propeller data (UIUC, APC 10 x 4.7 SF), k and c read at the
    hover rpm of the 1,897.6 g drone.                                        -> measured data
  * motor: Chapter 13's MN2212 V2.0 KV780 first-order model (Kt, Rm, Io).    -> datasheet
  * rotor inertia: Chapter 5 (propeller as a thin rod + bell).               -> estimated
  * heave damping: blade-element + momentum theory with Chapter 7's solidity. -> computed
  * rotor drag and body drag areas: ASSUMED, chosen so that the total drag at 8 m/s equals
    Chapter 8's 1.96 N (the 6.5 degree lean of R35). Lab 20.3 measures them from flight logs.
Axes: world NED, body FRD (x forward, y right, z down), as in Chapter 4 and both autopilots.
Units: SI throughout (m, kg, s, N, rad, V, A).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LABS = HERE.parent
RESULTS = HERE / "results"
for _ch in ("ch07", "ch13"):
    sys.path.insert(0, str(LABS / _ch))
import rotor      # noqa: E402  Chapter 7: measured propeller data
import motor as M  # noqa: E402  Chapter 13: the motor model

G = rotor.G                      # 9.807 m/s^2
RHO = rotor.RHO0                 # 1.225 kg/m^3, ISA sea level
RPM2RAD = 2 * math.pi / 60

# ---------------------------------------------------------------- mass properties (computed)
PACK_KG = 8 * 0.070 * 1.10 + 0.025          # two 4S1P P45B packs + parallel lead (Ch 14, R71)
PACK_BOX = (0.071, 0.086, 0.043)            # m: two 2 x 2 blocks of 21700 cells side by side
TRAY_TOP_Z = -0.033                         # m, CAD z of the packs' top face (under the tray)


def _box_inertia(m, a, b, c):
    """Solid box a x b x c (x, y, z) about its own centre, kg m^2."""
    return np.diag([m * (b * b + c * c), m * (a * a + c * c), m * (a * a + b * b)]) / 12


def mass_properties():
    """RD-2 v3: (mass kg, CG in CAD mm, inertia about the CG in FRD, battery x mm, parts)."""
    d = json.loads((LABS / "ch10" / "mass" / "rd2_mass.json").read_text())
    parts = [p for p in d["parts"] if p["name"] != "battery"]
    a, b, c = PACK_BOX
    z = (TRAY_TOP_Z - c / 2) * 1000
    pack = dict(name="battery", mass_g=PACK_KG * 1000, com_mm=[0.0, 0.0, z],
                inertia_kgm2=_box_inertia(PACK_KG, a, b, c).tolist())
    # slide the packs (and their tray) along x until the CG x is zero
    rest = [p for p in parts if p["name"] != "battery tray"]
    tray = next(p for p in parts if p["name"] == "battery tray")
    m_rest = sum(p["mass_g"] for p in rest)
    mx_rest = sum(p["mass_g"] * p["com_mm"][0] for p in rest)
    x = -mx_rest / (pack["mass_g"] + tray["mass_g"])
    pack["com_mm"][0] = x
    tray = dict(tray, com_mm=[x, tray["com_mm"][1], tray["com_mm"][2]])
    allp = rest + [tray, pack]
    m = sum(p["mass_g"] for p in allp) / 1000
    cg = sum(p["mass_g"] / 1000 * np.array(p["com_mm"]) for p in allp) / m
    inertia = np.zeros((3, 3))
    for p in allp:                                  # parallel-axis theorem (Steiner)
        r = (np.array(p["com_mm"]) - cg) / 1000
        inertia += np.array(p["inertia_kgm2"]) + p["mass_g"] / 1000 * (r @ r * np.eye(3) - np.outer(r, r))
    R = np.diag([1.0, -1.0, -1.0])                  # CAD (x fwd, y left, z up) -> FRD
    return m, cg, R @ inertia @ R.T, x, allp, m_rest


MASS, CG_CAD_MM, INERTIA, BATT_X_MM, _PARTS, _ = mass_properties()
INERTIA[np.abs(INERTIA) < 1e-9] = 0.0
IXX, IYY, IZZ = np.diag(INERTIA)
IXZ = INERTIA[0, 2]
WEIGHT = MASS * G

# ---------------------------------------------------------------- geometry (Ch 10 CAD)
R_ARM = 0.225                               # m, centre to motor axis
PROP_Z_CAD = 0.0472                         # m, propeller plane above the arms' centre line
ROTOR_Z = -(PROP_Z_CAD - CG_CAD_MM[2] / 1000)   # FRD z of the rotor plane relative to the CG
# ArduPilot and PX4 quad X numbering; spin seen from above
MOTORS = [  # (name, angle from +x towards +y (right) in FRD, spin: +1 CCW, -1 CW)
    ("1 front-right", 45.0, +1),
    ("2 rear-left", -135.0, +1),
    ("3 front-left", -45.0, -1),
    ("4 rear-right", 135.0, -1),
]


def rotor_positions(frame="quadx"):
    """Rotor hubs relative to the CG (FRD, m) and spins (+1 CCW from above)."""
    if frame == "quadx":
        ang = [a for _, a, _ in MOTORS]
        spin = [s for _, _, s in MOTORS]
    else:
        raise ValueError(frame)
    r = np.array([[R_ARM * math.cos(math.radians(a)), R_ARM * math.sin(math.radians(a)), ROTOR_Z]
                  for a in ang])
    return r, np.array(spin, dtype=float)


# ---------------------------------------------------------------- rotor (Ch 7 measured data)
PROP = rotor.PROP
PROP_R = rotor.diameter(PROP) / 2           # 0.127 m
DISK = math.pi * PROP_R ** 2
T_HOVER = WEIGHT / 4                        # N per rotor
RPM_HOVER = rotor.rpm_for_thrust(PROP, T_HOVER)
W_HOVER = RPM_HOVER * RPM2RAD               # rad/s
_t, _p = rotor.thrust_power(PROP, RPM_HOVER)
K_T = _t / W_HOVER ** 2                     # N/(rad/s)^2   (Ch 7 quotes 1.740e-7 N/rpm^2)
K_Q = _p / W_HOVER / W_HOVER ** 2           # N m/(rad/s)^2
C_YAW = K_Q / K_T                           # m: torque/thrust ratio (Ch 7: 0.0163)
SOLIDITY = 0.103                            # thrust-weighted (Ch 7, labs/ch07/geometry)
LIFT_SLOPE = 5.7                            # per rad, 2-D blade sections at Re ~85k: ASSUMED


def heave_coefficient():
    """dT/dV_axial per rotor at hover from blade-element + momentum theory (Section 20.5).
    Returns c_z such that T = K_T w^2 - c_z * w * v_axial (v_axial > 0 = air coming up
    through the disc from below, i.e. the rotor climbing into it)."""
    v_i = math.sqrt(T_HOVER / (2 * RHO * DISK))          # induced velocity at hover
    tip = W_HOVER * PROP_R
    lam = v_i / tip
    sa = SOLIDITY * LIFT_SLOPE
    dT_dV = RHO * DISK * tip * 2 * sa * lam / (16 * lam + sa)   # N per m/s
    return dT_dV / W_HOVER, dT_dV, v_i


C_Z, DTDV_HOVER, V_INDUCED = heave_coefficient()

# ---------------------------------------------------------------- drag (ASSUMED, see docstring)
DRAG_8MS = 0.5 * RHO * 0.05 * 8.0 ** 2      # Ch 8: C_D A = 0.05 m^2 gave 1.96 N at 8 m/s
MU_ROTOR = 0.07                             # 1/s: rotor (momentum) drag per unit mass, ASSUMED
CDA_XY = (DRAG_8MS - MU_ROTOR * MASS * 8.0) / (0.5 * RHO * 8.0 ** 2)   # body drag area, m^2
CDA_Z = 0.06                                # m^2, plates, arms and packs seen from above: ASSUMED
C_H = MU_ROTOR * MASS / (4 * W_HOVER)       # N s/(m rad): in-plane rotor drag, per rotor

# ---------------------------------------------------------------- motor + ESC (Ch 13) and supply (Ch 14)
_mot = M.MN2212[780]
KV_RAD = _mot["kv"] * RPM2RAD               # rad/s per volt
KT = 1 / KV_RAD                             # N m/A (= Ke, V s/rad)
R_MOTOR = _mot["rm"] + M.R_ESC + M.R_ESC_LEADS   # ohm: windings, two hot MOSFETs, XT30 + leads
I0 = _mot["io"]                             # A, no-load current
POLE_PAIRS = _mot["poles"] // 2             # 6
L_LL = M.L_LL_900 * (900 / _mot["kv"]) ** 2     # H, line to line (ASSUMED size, Ch 13)
K_COMM = 3 / math.pi * POLE_PAIRS * L_LL / 2    # ohm per rad/s: commutation drop (Ch 13)
V_OCV = 14.98                               # V: Ch 14 PACKS["liion2"].ocv(0.5), half charged
R_SUPPLY = 0.0241 + M.R_SHARED              # ohm: .r(0.5) of the two packs at 25 C + shared path
U_MIN, U_MAX = 0.0, 1.0                     # ESC command range (duty)
I_PROP = 0.013 * (2 * PROP_R) ** 2 / 12     # kg m^2: 13 g blade as a thin rod (Ch 5)
I_BELL = 0.030 * 0.014 ** 2                 # outrunner bell, about 30 g at 14 mm (Ch 5)
J_ROTOR = I_PROP + I_BELL


def r_eff(w):
    """Effective winding resistance including the commutation drop, ohm."""
    return R_MOTOR + K_COMM * abs(w)


def motor_currents(u, w, braking=True):
    """Motor currents (A) and bus voltage (V) for duties u and rotor speeds w (arrays).
    The ESC is a buck converter: motor voltage = u * V_bus, battery current = sum(u * I)."""
    u, w = np.asarray(u, float), np.asarray(w, float)
    e = np.abs(w) / KV_RAD
    r = R_MOTOR + K_COMM * np.abs(w)
    # V_bus = V_ocv - R_s * sum(u I),  I = (u V_bus - e) / r   ->  solve for V_bus
    v_bus = (V_OCV + R_SUPPLY * np.sum(u * e / r)) / (1 + R_SUPPLY * np.sum(u * u / r))
    i = (u * v_bus - e) / r
    if not braking:
        i = np.maximum(i, 0.0)
    return i, v_bus


def motor_steady(u, n=4):
    """Steady rotor speed (rad/s) when all n motors get duty u (hovering air)."""
    lo, hi = 0.0, u * V_OCV * KV_RAD
    for _ in range(80):
        w = 0.5 * (lo + hi)
        i, _ = motor_currents(np.full(n, u), np.full(n, w))
        if KT * (i[0] - I0) - K_Q * w * w > 0:
            lo = w
        else:
            hi = w
    return 0.5 * (lo + hi)


def duty_for_speed(w, n=4):
    """Duty that holds all n rotors steady at w (rad/s)."""
    lo, hi = 0.0, 1.0
    for _ in range(60):
        u = 0.5 * (lo + hi)
        if motor_steady(u, n) < w:
            lo = u
        else:
            hi = u
    return 0.5 * (lo + hi)


U_HOVER = duty_for_speed(W_HOVER)
I_HOVER, VBUS_HOVER = (float(x[0]) if np.ndim(x) else float(x)
                       for x in motor_currents(np.full(4, U_HOVER), np.full(4, W_HOVER)))


def motor_tau(w=W_HOVER):
    """Small-signal time constant of rotor speed at w (Section 20.3), one motor stepping a
    little. Back-EMF damping Kt^2/R plus the propeller's torque slope 2 K_Q w."""
    d_motor = KT * KT / r_eff(w)                          # N m s: back-EMF damping
    d_air = 2 * K_Q * w                                   # N m s: propeller torque slope
    return J_ROTOR / (d_motor + d_air)


def max_decel(w, braking=True, v_bus=V_OCV):
    """Fastest slow-down (rad/s^2) at speed w when the duty drops to zero. Without active
    braking the current cannot reverse, so only air drag and friction slow the rotor."""
    i = -(w / KV_RAD) / r_eff(w) if braking else 0.0
    return (KT * (i - I0) - K_Q * w * w) / J_ROTOR


TAU_MOTOR = motor_tau()


def summary():
    r, s = rotor_positions()
    lines = [
        f"RD-2 v3: mass {MASS * 1000:.1f} g, weight {WEIGHT:.2f} N",
        f"  battery (2 x 4S1P P45B, {PACK_KG * 1000:.0f} g) centre x = {BATT_X_MM:.1f} mm (CAD)",
        f"  CG (CAD, mm): x {CG_CAD_MM[0]:.2f}, y {CG_CAD_MM[1]:.2f}, z {CG_CAD_MM[2]:.1f}"
        f"  -> {-CG_CAD_MM[2]:.1f} mm below the arms (FRD)",
        f"  inertia FRD (kg m^2): Ixx {IXX:.5f}, Iyy {IYY:.5f}, Izz {IZZ:.5f}, Ixz {IXZ:+.5f}",
        f"  rotor plane {-ROTOR_Z * 1000:.1f} mm above the CG; arm {R_ARM * 1000:.0f} mm,"
        f" lever {abs(r[0, 0]) * 1000:.1f} mm",
        f"Rotor: hover {T_HOVER:.3f} N at {RPM_HOVER:.0f} rpm = {W_HOVER:.1f} rad/s",
        f"  K_T {K_T:.4e} N/(rad/s)^2 = {K_T / RPM2RAD ** -2:.4e} N/rpm^2;"
        f" K_Q {K_Q:.4e} N m/(rad/s)^2; c = {C_YAW * 1000:.2f} mm",
        f"  heave: v_i {V_INDUCED:.2f} m/s, dT/dV {DTDV_HOVER:.3f} N/(m/s) per rotor,"
        f" c_z {C_Z:.3e}; Z_w = {-4 * DTDV_HOVER / MASS:.3f} 1/s",
        f"Drag: total at 8 m/s {DRAG_8MS:.2f} N (Ch 8); rotor mu {MU_ROTOR:.2f} 1/s ->"
        f" {MU_ROTOR * MASS * 8:.2f} N, body C_D A {CDA_XY:.4f} m^2 ->"
        f" {0.5 * RHO * CDA_XY * 64:.2f} N; c_h {C_H:.3e}",
        f"Motor: Kt {KT:.5f}, R {R_MOTOR:.4f} ohm + commutation {K_COMM * 1000:.3f} mOhm per rad/s"
        f" ({K_COMM * W_HOVER * 1000:.0f} mOhm at hover), I0 {I0} A, J_rotor {J_ROTOR:.3e} kg m^2",
        f"  supply: OCV {V_OCV} V, R {R_SUPPLY * 1000:.1f} mOhm; hover I {I_HOVER:.2f} A per motor,"
        f" bus {VBUS_HOVER:.2f} V",
        f"  hover duty {U_HOVER:.3f}; small-signal tau {TAU_MOTOR * 1000:.1f} ms; duty cut to 0:"
        f" {max_decel(W_HOVER) / RPM2RAD:.0f} rpm/s with braking,"
        f" {max_decel(W_HOVER, False) / RPM2RAD:.0f} rpm/s without",
        f"  full duty: {motor_steady(1.0) / RPM2RAD:.0f} rpm, thrust {K_T * motor_steady(1.0) ** 2:.2f} N"
        f" per rotor, T/W {4 * K_T * motor_steady(1.0) ** 2 / WEIGHT:.2f} (no current cap)",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    print(summary())
