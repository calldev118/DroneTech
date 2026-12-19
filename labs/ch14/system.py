"""Shared model for Chapter 14: RD-2's whole propulsion and power system, end to end.

Every program in labs/ch14 imports this file. It joins the models of earlier chapters:
  Chapter 7   the measured propeller (labs/ch07/rotor.py: UIUC data, APC 10 x 4.7 Slow Flyer)
  Chapter 8   forward-flight power (labs/ch08/performance/rd2_perf.py)
  Chapter 11  wires, connectors and the power module (labs/ch11/elec.py)
  Chapter 12  packs and the equivalent-circuit simulator (labs/ch12/battery.py, ecm/ecm.py)
  Chapter 13  the motor and ESC model (labs/ch13/motor.py)
and adds four things: the mass budget, battery options (LiPo and Li-ion), a chain solver that works
for any pack and air density, and flight-time runs with RD-2's failsafes.

Three kinds of number live here, and the comments say which is which: values from earlier
chapters, datasheet values, and ASSUMED values that the thrust stand (Lab 14.1) or the bench
(Ch 39) replaces. Units: volts, amperes, ohms, watts, kilograms, metres, seconds, deg C.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
LABS = HERE.parent
for _p in (LABS / "ch13", LABS / "ch12", LABS / "ch12" / "ecm", LABS / "ch08",
           LABS / "ch08" / "performance", LABS / "ch11", LABS / "ch07"):
    sys.path.insert(0, str(_p))
import motor as M      # noqa: E402  Chapter 13 (imports ch07 rotor, ch08 flight, ch11 elec, ch12)
import battery as B    # noqa: E402  Chapter 12
import ecm             # noqa: E402  Chapter 12
import flight as F     # noqa: E402  Chapter 8
import rotor           # noqa: E402  Chapter 7
import elec            # noqa: E402  Chapter 11

G = rotor.G
RHO0 = rotor.RHO0
PROP = rotor.PROP
RPM2RAD = 2 * math.pi / 60

# ---- mass budget v2 (Chapter 10's CAD, 1,776.6 g) -----------------------------------------------
# (item, grams, group). Groups: structure, propulsion, battery, avionics, wiring, payload.
MASS_V2 = [
    ("Frame and landing gear (CAD v2)", 344.6, "structure"),
    ("4 motors, MN2212 KV780 (4 x 55)", 220.0, "propulsion"),
    ("4 ESCs (4 x 25)", 100.0, "propulsion"),
    ("4 propellers (4 x 13)", 52.0, "propulsion"),
    ("Battery, 4S 5,000 mAh LiPo", 520.0, "battery"),
    ("Flight controller, GNSS, power module", 110.0, "avionics"),
    ("RC receiver, telemetry radio", 40.0, "avionics"),
    ("Wiring, connectors, screws", 90.0, "wiring"),
    ("Camera and gimbal", 300.0, "payload"),
]
MASS_V2_G = sum(g for _, g, _ in MASS_V2)            # 1,776.6 g
BATT_V2_G = 520.0

# ---- requirements this chapter checks ------------------------------------------------------------
R1_MASS = 2.0           # kg, all-up limit (micro category)
R3_MIN = 18.0           # min, hover endurance with payload (goal 20)
R12_WH = 100.0          # Wh per pack (cabin baggage)
TW_WIND = 1 / (0.6 * math.cos(math.radians(6.5)))   # R35: 40 % reserve in 8 m/s wind -> 1.68
I_CAP = 40.0            # A, MOT_BAT_CURR_MAX (R69)
R4_RHO = F.density(1000.0, 40.0)                    # 1,000 m and 40 C: 0.9999 kg/m^3
LEH_RHO = F.density(3500.0, 25.0)                   # Leh in summer (Ch 5): about 0.766

# ---- a Li-ion cell for the equivalent-circuit model ----------------------------------------------
# OCV shape: the slow discharge of a published Ni-rich 21700 cell model (Chen 2020, LG M50, run in
# PyBaMM in Chapter 12, results/ocv_nmc.csv), used here for the Molicel P45B. Capacity: the P45B
# datasheet at 4.5 A (4.20 Ah), the current each cell carries in RD-2's hover. Resistance ASSUMED:
# 12 mOhm DC per cell (1.5 x the datasheet's 8 mOhm AC figure, as in Chapter 12), split 9 + 3.
_ocv = np.loadtxt(LABS / "ch12" / "results" / "ocv_nmc.csv", delimiter=",", skiprows=1)
_ocv = _ocv[np.argsort(_ocv[:, 0])]


def liion_ocv(soc):
    return np.interp(np.clip(soc, 0, 1), _ocv[:, 0], _ocv[:, 1])


P45B_CELL = dict(name="Molicel P45B (21700)", q_ah=4.20, v_nom=3.6, r0=9.0e-3, r1=3.0e-3,
                 tau1=20.0, mass=0.070, ocv=liion_ocv, v_min=2.5, i_max=45.0)


def lipo_cell(q_ah):
    """Chapter 12's model LiPo cell scaled to another capacity (R falls as the cell grows)."""
    c = dict(B.LIPO)
    f = q_ah / c["q_ah"]
    c.update(q_ah=q_ah, r0=c["r0"] / f, r1=c["r1"] / f, mass=c["mass"] * f,
             name=f"LiPo {q_ah * 1000:.0f} mAh")
    return c


class Pack:
    """A flight battery: s cells in series, p in parallel, in n_packs separate packs.

    mass_kg: everything that flies (cells, strip, wrap, leads, connectors, parallel lead).
    i_max: the honest continuous current of the whole battery (A).
    """

    def __init__(self, name, cell, s, p, n_packs, mass_kg, i_max, area, short):
        self.name, self.cell, self.s, self.p, self.n_packs = name, cell, s, p, n_packs
        self.mass, self.i_max, self.area, self.short = mass_kg, i_max, area, short
        self.q_ah = p * cell["q_ah"]
        self.wh = s * cell["v_nom"] * p * cell["q_ah"] * (4.5 / 4.2 if "P45B" in cell["name"]
                                                            else 1.0)   # label energy
        self.wh_each = self.wh / n_packs

    def ocv(self, soc):
        return self.s * float(self.cell["ocv"](soc))

    def r(self, soc=0.5, t_c=25.0, r_scale=1.0):
        c = self.cell
        return (self.s / self.p * (c["r0"] + c["r1"]) * B.r_temp_factor(t_c)
                * float(B.r_soc_factor(soc)) * r_scale)

    def simulate(self, p_watts, t_air=25.0, t0=None, q_scale=1.0, r_scale=1.0, v_stop=None,
                 t_end=7200.0, dt=0.5):
        load = p_watts if callable(p_watts) else ecm.constant("P", p_watts)
        return ecm.simulate(load, t_end, cell=self.cell, s=self.s, p=self.p, dt=dt,
                            t_air=t_air, t0=t0, area=self.area, mass=self.mass,
                            q_scale=q_scale, r_scale=r_scale, v_stop=v_stop)


LIPO_AREA = B.PACK_AREA                          # 155 x 48 x 35 mm box (Ch 5)
LIION_AREA_EACH = 2 * (0.043 * 0.043 + 2 * 0.043 * 0.071)   # four 21700 cells in a 2 x 2 block
PARALLEL_LEAD_KG = 0.025                         # 2 XT60 in, 1 out, 12 AWG: ASSUMED, weigh yours

PACKS = {
    "lipo5": Pack("4S LiPo 5,000 mAh (now)", lipo_cell(5.0), 4, 1, 1, 0.520, 36.0, LIPO_AREA,
                  "LiPo 5.0 Ah"),
    "lipo65": Pack("4S LiPo 6,500 mAh", lipo_cell(6.5), 4, 1, 1, 0.676, 46.8,
                   LIPO_AREA * 1.15, "LiPo 6.5 Ah"),
    "liion1": Pack("One 4S1P Li-ion, P45B", P45B_CELL, 4, 1, 1, 4 * 0.070 * 1.10, 45.0,
                   LIION_AREA_EACH, "1 x 4S1P P45B"),
    "liion2": Pack("Two 4S1P Li-ion packs, P45B, in parallel", P45B_CELL, 4, 2, 2,
                   8 * 0.070 * 1.10 + PARALLEL_LEAD_KG, 60.0, 2 * LIION_AREA_EACH,
                   "2 x 4S1P P45B"),
}
# i_max: LiPo, Chapter 12's honest 7C (36 A for 5 Ah); Li-ion, 45 A per cell but the XT60 (60 A)
# limits two packs; one 4S1P pack is limited by its cells (45 A).


def drone_mass(pack, extra_g=0.0):
    """All-up mass (kg) with this pack instead of the 520 g LiPo."""
    return (MASS_V2_G - BATT_V2_G + extra_g) / 1000 + pack.mass


def motor():
    return M.Motor.mn2212(780)


# ---- the chain: pack -> wiring -> ESCs -> motors -> propellers ---------------------------------
R_SHARED = M.R_SHARED          # leads, XT60, power module, PDB (Ch 11), out and back
R_ESC_LEADS = M.R_ESC_LEADS    # XT30 + 18 AWG per ESC
I_AV = M.I_AVIONICS            # A from the pack for the 5 V loads (Ch 11)


PROP_SCALE = [1.0, 1.0]        # thrust and power factors on the UIUC data (Lab 14.1 measures them)


def set_prop_scale(k_thrust=1.0, k_power=1.0):
    """Use a thrust-stand result: the real propeller's thrust and power over the UIUC data's."""
    PROP_SCALE[0], PROP_SCALE[1] = k_thrust, k_power


def prop_point(rpm, rho=RHO0, prop=PROP):
    q, t = M.prop_torque(rpm, rho, prop)
    return q * PROP_SCALE[1], t * PROP_SCALE[0]


def chain(mot, duty, v_ocv, r_pack, rho=RHO0, prop=PROP, n=4, comm=True):
    """All n motors at one duty: solve rpm and every current and voltage (as Chapter 13's
    system_point, but for any pack OCV and resistance and any air density)."""
    lo, hi = 200.0, 25000.0
    out = None
    for _ in range(70):
        rpm = 0.5 * (lo + hi)
        q, t = prop_point(rpm, rho, prop)
        pt = mot.point(rpm, q, comm)
        i_m = pt["i"]
        p_esc = i_m ** 2 * M.R_ESC + M.P_SW_PER_A * i_m
        v_bus = v_ocv
        for _ in range(40):
            i_b = (pt["p_in"] + p_esc) / max(v_bus, 1.0)
            i_tot = n * i_b + I_AV
            v_new = v_ocv - i_tot * (r_pack + R_SHARED) - i_b * R_ESC_LEADS
            if abs(v_new - v_bus) < 1e-7:
                break
            v_bus = v_new
        if pt["v"] > duty * v_bus - i_m * M.R_ESC:
            hi = rpm
        else:
            lo = rpm
        out = dict(rpm=rpm, thrust=t, torque=q, i_m=i_m, i_b=i_b, i_tot=i_tot, v_bus=v_bus,
                   v_term=v_ocv - i_tot * r_pack, p_esc=p_esc, **pt)
    out["p_term"] = out["i_tot"] * out["v_term"]           # power leaving the pack terminals
    out["p_cells"] = out["i_tot"] * v_ocv                   # power the cells give up (incl. own R)
    out["duty"] = duty
    return out


def at_thrust(mot, thrust, v_ocv, r_pack, rho=RHO0, prop=PROP):
    """The operating point that gives this thrust per rotor (bisection on duty)."""
    lo, hi = 0.02, 1.0
    s = None
    for _ in range(40):
        d = 0.5 * (lo + hi)
        s = chain(mot, d, v_ocv, r_pack, rho, prop)
        if s["thrust"] < thrust:
            lo = d
        else:
            hi = d
    return s


def full(mot, v_ocv, r_pack, rho=RHO0, i_cap=I_CAP, prop=PROP):
    """Full throttle, with the battery-current cap (MOT_BAT_CURR_MAX) if it bites."""
    s = chain(mot, 1.0, v_ocv, r_pack, rho, prop)
    if i_cap is None or s["i_tot"] <= i_cap:
        s["capped"] = False
        return s
    lo, hi = 0.05, 1.0
    for _ in range(40):
        d = 0.5 * (lo + hi)
        s = chain(mot, d, v_ocv, r_pack, rho, prop)
        if s["i_tot"] > i_cap:
            hi = d
        else:
            lo = d
    s["capped"] = True
    return s


def hover(pack, mass=None, soc=0.5, rho=RHO0, t_c=25.0, r_scale=1.0, mot=None):
    mass = drone_mass(pack) if mass is None else mass
    mot = mot or motor()
    return at_thrust(mot, mass * G / 4, pack.ocv(soc), pack.r(soc, t_c, r_scale), rho)


def thrust_to_weight(pack, mass=None, soc=0.5, rho=RHO0, t_c=25.0, r_scale=1.0, i_cap=I_CAP,
                     mot=None):
    mass = drone_mass(pack) if mass is None else mass
    mot = mot or motor()
    s = full(mot, pack.ocv(soc), pack.r(soc, t_c, r_scale), rho, i_cap)
    s["tw"] = 4 * s["thrust"] / (mass * G)
    return s


# ---- flight time ---------------------------------------------------------------------------------
RTL_LEFT, LAND_LEFT = 0.20, 0.10     # R62: return at 20 % left, land at 10 % (counted mAh)


def endurance(pack, mass=None, rho=RHO0, t_air=25.0, t0=None, q_scale=1.0, r_scale=1.0,
              q_set=None, p_extra=0.0):
    """Hover until the mAh counter says 20 % left (R62's RTL); also 10 % and the voltage path.

    The hover power is solved by the chain at half charge (power at the pack terminals).
    q_set: the capacity set in BATT_CAPACITY (default: this pack's true capacity when new).
    """
    mass = drone_mass(pack) if mass is None else mass
    h = hover(pack, mass, 0.5, rho, t_air if t0 is None else t0, r_scale)
    p = h["p_term"] + p_extra
    r = pack.simulate(p, t_air=t_air, t0=t0, q_scale=q_scale, r_scale=r_scale, v_stop=3.0
                      if "LiPo" in pack.cell["name"] else 2.8)
    q_set = pack.q_ah if q_set is None else q_set
    used = r["ah"] / q_set
    t = r["t"]

    def first(mask):
        idx = np.flatnonzero(mask)
        return t[idx[0]] / 60 if idx.size else float("nan")

    return dict(p=p, hover=h, mass=mass, run=r, t20=first(used >= 1 - RTL_LEFT),
                t10=first(used >= 1 - LAND_LEFT), t_end=t[-1] / 60, q_set=q_set)


def write_csv(name, header, rows):
    RESULTS.mkdir(exist_ok=True)
    with open(RESULTS / name, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in rows:
            w.writerow([f"{x:.6g}" if isinstance(x, float) else x for x in r])


if __name__ == "__main__":
    mot = motor()
    lp = PACKS["lipo5"]
    h = hover(lp, MASS_V2_G / 1000)
    f = thrust_to_weight(lp, MASS_V2_G / 1000, i_cap=None)
    c = thrust_to_weight(lp, MASS_V2_G / 1000)
    print(f"Check against Chapter 13 (LiPo, half charge, {MASS_V2_G:.1f} g):")
    print(f"  hover {h['rpm']:.0f} rpm, {h['i_m']:.2f} A per motor, duty {h['duty']:.3f}, "
          f"{4 * h['i_b'] * h['v_bus']:.1f} W at the ESCs, {h['p_term']:.1f} W at the pack")
    print(f"  full {f['rpm']:.0f} rpm T/W {f['tw']:.2f} {f['i_tot']:.1f} A; "
          f"40 A cap {c['rpm']:.0f} rpm T/W {c['tw']:.2f}, {c['i_m']:.1f} A per motor")
    print(f"R35 needs T/W >= {TW_WIND:.3f}; R4 corner density {R4_RHO:.4f}, Leh {LEH_RHO:.4f}")
    for k, p in PACKS.items():
        print(f"  {k:7s} {p.name:42s} {p.mass * 1000:5.0f} g {p.wh:6.1f} Wh "
              f"({p.wh_each:5.1f} each) {p.q_ah:.2f} Ah R {p.r() * 1000:5.1f} mOhm "
              f"drone {drone_mass(p) * 1000:6.1f} g")
