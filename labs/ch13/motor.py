"""Shared numbers and the motor model for Chapter 13. Every program in labs/ch13 imports it.

Three kinds of number live here, and the comments say which is which:
  * datasheet values of real motors (T-Motor MN2212 V2.0, read from the maker's store page),
  * RD-2's propeller, battery and wiring from earlier chapters (labs/ch07, ch08, ch11, ch12),
  * model parameters (the first-order DC motor model, Section 13.3) that Lab 13.1 measures.

The first-order model (M. Drela, "First-Order DC Electric Motor Model", MIT, 2007):
    E = rpm / KV           back-EMF, volts (DC-equivalent, line to line)
    V = E + I Rm           voltage the windings need
    Q = Kt (I - Io)        shaft torque, Kt = 60 / (2 pi KV) N m/A
Units: volts, amperes, ohms, henries, newton-metres, rpm, watts, kg, deg C.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
for _ch in ("ch07", "ch08", "ch11", "ch12"):
    sys.path.insert(0, str(HERE.parent / _ch))
import rotor     # noqa: E402  Chapter 7: measured propeller data (UIUC, APC 10 x 4.7 SF)
import flight    # noqa: E402  Chapter 8: RD-2 constants
import elec      # noqa: E402  Chapter 11: wiring and ESC numbers
import battery   # noqa: E402  Chapter 12: the LiPo cell model

G = rotor.G
RHO0 = rotor.RHO0
RPM2RAD = 2 * math.pi / 60

# ---- real motors: T-Motor MN2212 V2.0 (store.tmotor.com, page read 2026-12-16) -----------------
# "9N12P": 9 stator teeth (N), 12 magnet poles (P) -> 6 pole pairs. Stator 22 mm x 13 mm.
# Resistance is the maker's "internal resistance" (line to line). Idle current at 10 V.
MN2212 = {
    780: dict(name="T-Motor MN2212 V2.0 KV780", kv=780, rm=0.173, io=0.4, v_io=10.0,
              poles=12, slots=9, mass=0.055, i_max=13.0, p_max=200.0),
    920: dict(name="T-Motor MN2212 V2.0 KV920", kv=920, rm=0.142, io=0.5, v_io=10.0,
              poles=12, slots=9, mass=0.054, i_max=15.0, p_max=220.0),
}
# The maker's bench tables, both "T-MOTOR 9545B" propeller (9.5 x 4.5 inch), as printed:
# (throttle %, current A, power W, thrust g, rpm). Section 13.3 checks them with physics.
MN2212_TEST = {
    780: dict(volts=14.8, prop_in=9.5, rows=[(50, 2.1, 31.08, 293, 4260), (65, 4.0, 59.2, 476, 5300),
                                            (75, 5.6, 82.88, 605, 5960), (85, 7.4, 109.52, 742, 6000),
                                            (100, 10.3, 152.44, 918, 7350)]),
    920: dict(volts=11.1, prop_in=9.5, rows=[(50, 1.6, 17.76, 176, 4400), (65, 3.0, 33.3, 289, 5500),
                                            (75, 4.3, 47.73, 385, 6400), (85, 5.8, 64.38, 475, 7000),
                                            (100, 8.1, 89.91, 617, 7800)]),
}

# ---- RD-2 from earlier chapters ------------------------------------------------------------------
RD2_MASS = battery.RD2_MASS            # 1.7766 kg, CAD v2 (Ch 10)
RD2_W = RD2_MASS * G
RD2_D = rotor.RD2_D                    # 0.254 m, 10 x 4.7 propeller (Ch 7, R29)
PROP = rotor.PROP
CELLS = 4
R_PACK = 0.020                         # ohm, 4S pack after a second or more (Ch 12: 16 instant, 20)
R_SHARED = sum(r for _, r, w in elec.PATH if w == "all") - elec.R_PACK   # leads, XT60, PM, PDB
R_ESC_LEADS = sum(r for _, r, w in elec.PATH if w == "esc")              # XT30 + 18 AWG, per ESC
I_AVIONICS = 0.25                      # A from the pack for the 5 V loads (Ch 11)

# ---- RD-2's ESC (Ch 11's MOSFET numbers) --------------------------------------------------------
RDS_HOT = 1.9e-3 * 1.6                 # ohm per MOSFET, hot (Ch 11)
R_ESC = 2 * RDS_HOT                    # two MOSFETs conduct at any moment in six-step drive
P_SW_PER_A = 0.013                     # W per ampere: switching + dead time of the PWM leg (Ch 11)
D_MAX = 1.0                            # largest duty the ESC gives (some cap it at 0.95-0.98)

# ---- winding inductance -------------------------------------------------------------------------
# Line-to-line inductance of a 900-KV-class winding. ASSUMED (Ch 11 used 30 uH as "typical size");
# Lab 13.1 measures yours with an LCR meter. It scales with turns squared, i.e. as 1 / KV^2.
L_LL_900 = 30e-6


def prop_torque(rpm, rho=RHO0, prop=PROP):
    """Static shaft torque (N m) and thrust (N) of RD-2's propeller at rpm (measured data)."""
    t, p = rotor.thrust_power(prop, rpm, rho)
    return p / (rpm * RPM2RAD), t


def rd2_hover(mass=RD2_MASS, rho=RHO0):
    """Per-rotor hover rpm, torque (N m), shaft power (W) at this mass."""
    rpm, p = flight.rd2_hover_measured(mass=mass, rho=rho)
    return rpm, p / (rpm * RPM2RAD), p


class Motor:
    """First-order brushless motor model with an optional six-step commutation drop.

    kv: rpm per volt; rm: line-to-line resistance (ohm); io: no-load current (A) at v_io volts;
    l_ll: line-to-line inductance (H); pole_pairs: magnet pole pairs (eRPM = rpm x pole_pairs).
    """

    def __init__(self, kv, rm, io, v_io=10.0, l_ll=None, pole_pairs=6, mass=0.055, i_max=None,
                 name=None, t_coef=True):
        self.kv, self.rm, self.io, self.v_io = kv, rm, io, v_io
        self.l_ll = L_LL_900 * (900 / kv) ** 2 if l_ll is None else l_ll
        self.pp, self.mass, self.i_max = pole_pairs, mass, i_max
        self.name = name or f"{kv:.0f} KV"
        self.kt = 60 / (2 * math.pi * kv)        # N m/A, = Ke in V s/rad
        self.t_coef = t_coef

    @classmethod
    def mn2212(cls, kv, **kw):
        d = MN2212[kv]
        return cls(d["kv"], d["rm"], d["io"], d["v_io"], pole_pairs=d["poles"] // 2,
                   mass=d["mass"], i_max=d["i_max"], name=d["name"], **kw)

    @classmethod
    def rewound(cls, kv, base=920, **kw):
        """The same stator wound for another KV: R ~ 1/KV^2, Io (at 10 V) ~ KV^1.4, I_max ~ KV.

        R scales with turns over wire area, both set by the turn count N ~ 1/KV. The Io exponent
        is fitted to the two real MN2212 windings (0.4 A at 780, 0.5 A at 920).
        """
        d = MN2212[base]
        f = kv / d["kv"]
        return cls(kv, d["rm"] / f ** 2, d["io"] * f ** 1.4, d["v_io"], pole_pairs=d["poles"] // 2,
                   mass=d["mass"], i_max=d["i_max"] * f, name=f"{kv:.0f} KV (rewound MN2212)", **kw)

    def e(self, rpm):
        return rpm / self.kv

    def comm_drop(self, rpm, i):
        """Average voltage lost while the current moves from one phase to the next (six-step).

        Same law as the overlap drop of a three-phase bridge rectifier: dV = (3/pi) w_e L_s I,
        with L_s the inductance per phase (half the line-to-line value).
        """
        we = rpm * RPM2RAD * self.pp
        return 3 / math.pi * we * (self.l_ll / 2) * i

    def point(self, rpm, torque, comm=True, t_wind=None):
        """Electrical side of an operating point: current, voltage, power, efficiency, losses."""
        rm = self.rm if t_wind is None else self.rm * (1 + elec.ALPHA_CU * (t_wind - 25))
        i = torque / self.kt + self.io
        e = self.e(rpm)
        dv = self.comm_drop(rpm, i) if comm else 0.0
        v = e + i * rm + dv
        p_shaft = torque * rpm * RPM2RAD
        p_cu = i * i * rm
        p_noload = self.io * e                    # iron + bearing + air losses
        # dV x I is not burnt: during each commutation the outgoing phase hands its energy back
        # through a diode (Section 13.8). The drop only raises the voltage the ESC must apply.
        p_in = p_shaft + p_cu + p_noload
        return dict(i=i, e=e, v=v, dv=dv, p_in=p_in, p_shaft=p_shaft, p_cu=p_cu,
                    p_noload=p_noload, eff=p_shaft / p_in, f_e=rpm * self.pp / 60,
                    erpm=rpm * self.pp)


def system_point(motor, duty, soc=0.5, rho=RHO0, comm=True, n_motors=4, prop=PROP, t_cell=25,
                 cells=CELLS):
    """All four motors at the same duty: solve rpm, currents and voltages through the whole chain.

    Battery (OCV - I R) -> shared path -> each ESC (duty, MOSFETs) -> motor -> propeller.
    """
    ocv = cells * battery.lipo_ocv(soc)
    r_pack = R_PACK * cells / CELLS * battery.r_temp_factor(t_cell)
    lo, hi = 200.0, 25000.0
    out = None
    for _ in range(80):
        rpm = 0.5 * (lo + hi)
        q, t = prop_torque(rpm, rho, prop)
        pt = motor.point(rpm, q, comm)
        i_m = pt["i"]
        # battery current per ESC from power balance; iterate the bus voltage a few times
        v_bus = ocv
        for _ in range(30):
            p_esc_loss = i_m ** 2 * R_ESC + P_SW_PER_A * i_m
            i_b = (pt["p_in"] + p_esc_loss) / v_bus
            i_tot = n_motors * i_b + I_AVIONICS
            v_bus_new = ocv - i_tot * (r_pack + R_SHARED) - i_b * R_ESC_LEADS
            if abs(v_bus_new - v_bus) < 1e-6:
                break
            v_bus = v_bus_new
        v_avail = duty * v_bus - i_m * R_ESC      # average volts the ESC can put on the windings
        if pt["v"] > v_avail:
            hi = rpm
        else:
            lo = rpm
        out = dict(rpm=rpm, thrust=t, torque=q, i_m=i_m, i_b=i_b, i_tot=i_tot, v_bus=v_bus,
                   v_m=pt["v"], duty_needed=(pt["v"] + i_m * R_ESC) / v_bus, p_esc=p_esc_loss,
                   **{k: pt[k] for k in ("e", "dv", "p_shaft", "p_cu", "p_noload", "eff", "f_e",
                                         "erpm")})
    out["p_batt"] = out["i_b"] * out["v_bus"]
    out["eff_sys"] = out["p_shaft"] / out["p_batt"]
    return out


def thrust_point(motor, thrust, soc=0.5, rho=RHO0, comm=True, prop=PROP, cells=CELLS):
    """The duty, currents and losses for a given thrust per motor (bisection on duty)."""
    lo, hi = 0.02, 1.0
    for _ in range(50):
        d = 0.5 * (lo + hi)
        s = system_point(motor, d, soc, rho, comm, prop=prop, cells=cells)
        if s["thrust"] < thrust:
            lo = d
        else:
            hi = d
    s["duty"] = 0.5 * (lo + hi)
    return s


if __name__ == "__main__":
    rpm, q, p = rd2_hover()
    print(f"RD-2 hover per rotor at {RD2_MASS*1000:.1f} g: {rpm:.0f} rpm, {q:.4f} N m, {p:.1f} W shaft")
    print(f"shared path {R_SHARED*1e3:.2f} mOhm, per-ESC leads {R_ESC_LEADS*1e3:.2f} mOhm")
    for kv in (780, 920):
        m = Motor.mn2212(kv)
        h = thrust_point(m, RD2_W / 4)
        f = system_point(m, D_MAX)
        print(f"{m.name}: L_ll {m.l_ll*1e6:.1f} uH | hover duty {h['duty']:.3f} I_m {h['i_m']:.2f} "
              f"A V_m {h['v_m']:.2f} V eff {h['eff']:.3f} sys {h['eff_sys']:.3f} P_batt "
              f"{4*h['p_batt']:.1f} W | full {f['rpm']:.0f} rpm {f['thrust']/G*1000:.0f} g "
              f"T/W {4*f['thrust']/RD2_W:.2f} I_m {f['i_m']:.1f} A I_tot {f['i_tot']:.1f} A "
              f"V_bus {f['v_bus']:.2f} dv {f['dv']:.2f} V")
