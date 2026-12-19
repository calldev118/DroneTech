"""Lab 37.2: choosing RD-3's VTOL layout and sizing RD-3Q's lift system.

Run:  tools/venv/bin/python labs/ch37/rd3q_sizing.py      (about 5 s)

1. Fit: how big a lift propeller fits between the wing, the tail and the cruise propeller.
2. Lift propeller: the five 12- and 13-inch propellers with measured static data (Ch 7).
3. Lift power: hover and full throttle through motor, ESC, wiring and the three packs.
4. VTOL energy: take-off, transition, back-transition and landing, with a hover reserve.
5. Cruise: what the extra mass and the stopped lift system cost in power and endurance.
6. Wing loads: root bending in flight and in hover, against Chapter 9's design case.
7. Booms: first bending frequency of each motor arm against the hover rpm band.
8. Hover in wind: lean angle and thrust margin, quadplane against tailsitter.
9. Configurations: quadplane, tailsitter, tilt-rotor and a multirotor for the same job.
Writes results/sizing.json (Worked examples 37.6 to 37.9, Figures 37.8 and 37.9).
"""
import json
import math
from pathlib import Path

import numpy as np

import rd3q as Q

rd3, rotor, M = Q.rd3, Q.rotor, Q.M
HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO0 = Q.G, Q.RHO0
ETA_P, ETA_ME = rd3.F.RD3_ETA_P, rd3.F.RD3_ETA_ME        # cruise: 0.73, 0.85 (Ch 7)
K = rd3.F.RD3_K                                          # 0.0468 = 1 / (pi AR e)
I_AV = 0.6                                               # A, autopilot, radio, camera idle


# ------------------------------------------------------------------ 1 fit
def fit():
    rows = []
    for d_in in (11, 12, 13, 14, 15, 16):
        r = d_in * 0.0254 / 2
        d_min = rd3.C + Q.CLEAR - Q.CG + r
        xf, xr = Q.CG - d_min, Q.CG + d_min
        tail_le = rd3.X_TAIL_AC - 0.25 * rd3.CT
        rows.append(dict(d_in=d_in, d_arm_min=round(d_min, 3),
                         inner_gap=round(Q.Y_BOOM - r - Q.R_CRUISE, 3),
                         tail_gap=round(tail_le - (xr + r), 3),
                         tip_gap=round(2 * Q.Y_BOOM - 2 * r, 3)))
    return rows


# ------------------------------------------------------------------ 2 lift propellers
def props(m):
    t = m * G / 4
    out = {}
    for p in ("apce_12x6", "apce_12x8", "apce_13x65", "apce_13x8", "apce_13x10"):
        rpm = rotor.rpm_for_thrust(p, t)
        thr, pw = rotor.thrust_power(p, rpm)
        a = math.pi * (rotor.diameter(p) / 2) ** 2
        out[p] = dict(rpm=round(rpm), p_shaft=round(pw, 1),
                      fm=round(rotor.ideal_power(thr, a) / pw, 3),
                      disc_loading=round(t / a, 1), rpm_limit=round(150000 / (rotor.diameter(p) / 0.0254)))
    return out


# ------------------------------------------------------------------ 3 lift power
def point(mot, duty=None, thrust=None, soc=0.5, rho=RHO0, prop=Q.LIFT_PROP):
    """Four lift motors at one duty (or one thrust each): rpm, currents, voltages, power."""
    v0 = Q.v_ocv(soc)
    r_tot = Q.R_PACK + Q.R_PATH

    def at_rpm(rpm):
        t, p = rotor.thrust_power(prop, rpm, rho)
        q = p / (rpm * 2 * math.pi / 60)
        pt = mot.point(rpm, q)
        p_esc = pt["i"] ** 2 * M.R_ESC + M.P_SW_PER_A * pt["i"]
        v_bus = v0
        for _ in range(30):
            i_b = (pt["p_in"] + p_esc) / v_bus
            v_bus = max(v0 - (4 * i_b + I_AV) * r_tot, 0.3 * v0)   # past the pack's limit
        return t, p, pt, p_esc, i_b, v_bus

    lo, hi = 300.0, 12000.0
    for _ in range(60):
        rpm = 0.5 * (lo + hi)
        t, p, pt, p_esc, i_b, v_bus = at_rpm(rpm)
        if thrust is not None:
            go_up = t < thrust
        else:
            go_up = pt["v"] < duty * v_bus - pt["i"] * M.R_ESC
        lo, hi = (rpm, hi) if go_up else (lo, rpm)
    i_tot = 4 * i_b + I_AV
    return dict(rpm=round(rpm), thrust=round(t, 2), p_shaft=round(p, 1), i_motor=round(pt["i"], 2),
                i_pack=round(i_tot, 1), i_cell=round(i_tot / Q.PACK_P, 1), v_bus=round(v_bus, 2),
                duty=round(pt["v"] / v_bus, 3), p_elec=round(4 * (pt["p_in"] + p_esc), 1),
                eff_motor=round(pt["eff"], 3), eff_chain=round(4 * p / (i_tot * v0), 3))


def kv_scan(m):
    """T/W at full throttle against KV (same stator, rewound), and the hover power."""
    rows = []
    for kv in (580, 650, 720, 800, 880):
        mot = Q.lift_motor(Q.lift_motor_for(kv))
        h = point(mot, thrust=m * G / 4)
        r = dict(kv=kv, rm=Q.lift_motor_for(kv)["rm"], p_hover=h["p_elec"], i_hover=h["i_motor"])
        for s in (1.0, 0.5, 0.2):
            f = point(mot, duty=1.0, soc=s)
            r[f"tw{int(s * 100)}"] = round(4 * f["thrust"] / (m * G), 2)
        r["i_pack_full20"] = point(mot, duty=1.0, soc=0.2)["i_pack"]
        rows.append(r)
    return rows


def lift_power(m):
    mot = Q.lift_motor()
    hov = point(mot, thrust=m * G / 4)
    full = {f"soc{int(s * 100)}": point(mot, duty=1.0, soc=s) for s in (1.0, 0.5, 0.2)}
    for v in full.values():
        v["tw"] = round(4 * v["thrust"] / (m * G), 2)
    climb = point(mot, thrust=m * G / 4 * 1.15)              # ~2.5 m/s climb, 15 % more
    return dict(hover=hov, climb=climb, full=full)


# ------------------------------------------------------------------ 4 VTOL energy
def vtol_energy(lp, v_cruise=16.0):
    """Each VTOL phase: (seconds, watts). Rates are RD-3Q's parameters (Lab 37.4)."""
    p_h, p_c = lp["hover"]["p_elec"], lp["climb"]["p_elec"]
    p_fw = 300.0                                    # cruise motor near full while accelerating
    ph = [
        ("spool up and lift off", 5, p_h),
        ("climb to 30 m at 2.5 m/s", 12, p_c),
        ("transition: accelerate to 13.6 m/s", 8, p_h + p_fw),
        ("lift motors ramp down (Q_TRANSITION_MS 5 s)", 5, 0.5 * p_h + p_fw),
        ("back-transition: 16 to 0 m/s at 2 m/s^2", 8, 0.6 * p_h),
        ("reposition over the landing point", 10, p_h),
        ("descend 30 to 6 m at 1.5 m/s", 16, 0.9 * p_h),
        ("final 6 m at 0.5 m/s", 12, 0.95 * p_h),
    ]
    rows = [dict(phase=n, s=s, w=round(w), wh=round(s * w / 3600, 2)) for n, s, w in ph]
    used = sum(r["wh"] for r in rows)
    reserve = 60 * p_h / 3600                       # one go-around: a minute more of hover
    return dict(phases=rows, wh=round(used, 1), reserve_wh=round(reserve, 1),
                total_wh=round(used + reserve, 1), seconds=sum(r["s"] for r in rows))


# ------------------------------------------------------------------ 5 cruise
def perf(m, cd0, e_wh=Q.E_WH, vtol_wh=0.0, vs_clmax=rd3.CLMAX):
    v = np.linspace(9.0, 26.0, 341)
    q = 0.5 * RHO0 * v * v
    cl = m * G / (q * rd3.S)
    p_batt = q * rd3.S * (cd0 + K * cl * cl) * v / (ETA_P * ETA_ME)
    vs = math.sqrt(2 * m * G / (RHO0 * rd3.S * vs_clmax))
    ok = v >= 1.3 * vs
    i_mp = int(np.argmin(np.where(ok, p_batt, np.inf)))
    i_mr = int(np.argmin(np.where(ok, p_batt / v, np.inf)))
    p16 = float(np.interp(16.0, v, p_batt))
    e_cruise = (1 - Q.RESERVE) * e_wh - vtol_wh
    return dict(mass=round(m, 3), cd0=round(cd0, 4), v_stall=round(vs, 2), v_min=round(1.3 * vs, 2),
                p16=round(p16, 1), endurance16=round(e_cruise / p16 * 60, 1),
                v_best_end=round(float(v[i_mp]), 1), p_best_end=round(float(p_batt[i_mp]), 1),
                v_best_range=round(float(v[i_mr]), 1),
                ld16=round(m * G / (p16 * ETA_P * ETA_ME / 16.0), 2)), (v, p_batt)


def survey_area(endur_min, v=16.0):
    """Hectares per flight with Chapter 36's survey plan (R235: 150 m lead-ins). The VTOL
    aircraft needs no long climb-out or landing pattern: 6 min of overheads, not 12."""
    spacing, line, lead, r_turn = 42.3, 1000.0, 150.0, 42.3
    eff = line / (line + lead + math.pi * r_turn)
    return round((endur_min - 6.0) * 60 * v * eff * spacing / 1e4)


def cruise(vtol_wh):
    m_q = Q.mass()
    two = [p for p in Q.PARTS]
    cases = {
        "RD-3 v2": perf(rd3.mass(), rd3.CD0),
        "v2 at RD-3Q mass": perf(m_q, rd3.CD0),
        "RD-3Q": perf(m_q, Q.CD0_Q, vtol_wh=vtol_wh),
        "RD-3Q, two packs": perf(m_q - Q.BATTERY[1] / 3, Q.CD0_Q, e_wh=2 * 64.8, vtol_wh=vtol_wh),
    }
    out = {k: v[0] for k, v in cases.items()}
    out["RD-3 v2"]["hectares"] = None                       # Chapter 36: 386 ha
    for k in ("RD-3Q", "RD-3Q, two packs"):
        out[k]["hectares"] = survey_area(out[k]["endurance16"])
    curves = {k: v[1] for k, v in cases.items()}
    return out, curves, two


# ------------------------------------------------------------------ 6 wing loads
def wing_loads():
    """Root bending moment of one half-wing (N m). Schrenk lift as Chapter 9 (7.93 N m at 1 g
    for 3.5 kg); masses on the wing relieve it in flight; in hover the thrust is at the booms."""
    half = 0.4622                                   # Schrenk centroid factor x span (Ch 9)
    m_q = Q.mass()
    m_wing_side = sum(p[1] for p in Q.LIFT_PARTS if p[3] > 0)        # lift system, one side
    y_lift = sum(p[1] * p[3] for p in Q.LIFT_PARTS if p[3] > 0) / m_wing_side
    w_half_wing = 0.564 / 2 * G                     # wing's own weight, centroid at b/4
    flight_1g = m_q * G / 2 * half - m_wing_side * G * y_lift
    hover_1g = m_q * G / 2 * Q.Y_BOOM - m_wing_side * G * y_lift - w_half_wing * 0.5
    ch9_1g = 3.5 * G / 2 * half
    return dict(ch9_design_1g=round(ch9_1g, 2), ch9_limit_4g=round(4 * ch9_1g, 1),
                rd3q_flight_1g_no_relief=round(m_q * G / 2 * half, 2),
                lift_side_kg=round(m_wing_side, 3), y_lift=round(y_lift, 3),
                rd3q_flight_1g=round(flight_1g, 2), rd3q_flight_4g=round(4 * flight_1g, 1),
                rd3q_hover_1g=round(hover_1g, 2), rd3q_hover_tw2=round(2 * hover_1g, 1),
                pitch_torque_5n=round(5.0 * Q.D_ARM * 2, 2))


# ------------------------------------------------------------------ 7 booms
def booms(lp):
    """Cantilever from the clamp at the leading edge (front) or trailing edge (rear) to the
    motor; tip mass motor + propeller + ESC; f = sqrt(3EI / (L^3 (m + 0.24 m_beam))) / 2 pi."""
    m_tip = Q.LIFT_MOTOR["mass"] + 0.025 + 0.020
    rows = []
    for od, idd in ((0.020, 0.018), (0.022, 0.020), (0.025, 0.023), (0.025, 0.022)):
        i_ = math.pi / 64 * (od ** 4 - idd ** 4)
        kg_m = Q.BOOM_RHO * math.pi / 4 * (od ** 2 - idd ** 2)
        f = {}
        for name, L in (("front", 0.0 - Q.X_FRONT), ("rear", Q.X_REAR - rd3.C)):
            k = 3 * Q.BOOM_E * i_ / L ** 3
            f[name] = round(math.sqrt(k / (m_tip + 0.24 * kg_m * L)) / (2 * math.pi), 1)
        rows.append(dict(tube=f"{od * 1000:.0f} x {idd * 1000:.0f}", g_per_boom=round(kg_m * Q.BOOM_L * 1000),
                         **f))
    hov = lp["hover"]["rpm"] / 60
    band = (round(0.8 * hov, 1), round(lp["full"]["soc100"]["rpm"] / 60, 1))
    return dict(rows=rows, hover_1x=round(hov, 1), band_1x=band,
                blade_pass_hover=round(2 * hov, 1), lengths=(round(-Q.X_FRONT, 3),
                                                              round(Q.X_REAR - rd3.C, 3)))


# ------------------------------------------------------------------ 8 hover in wind
def hover_wind(m, w=8.0):
    """Steady hover in wind w: drag D = q CD A of what faces the wind; lean = atan(D / W)."""
    q = 0.5 * RHO0 * w * w
    wt = m * G
    cases = {
        # quadplane, nose into wind: wing edge-on (its lift even helps), drag of pod + booms
        "quadplane, nose into wind": 1.0 * 0.03,
        # quadplane, wind from the side: pod, fin, booms side-on
        "quadplane, wind from the side": 1.1 * (0.06 + rd3.SV + 2 * Q.BOOM_OD * Q.BOOM_L),
        # tailsitter: the whole wing faces the wind (flat plate CD 1.2)
        "tailsitter, wing facing the wind": 1.2 * rd3.S,
    }
    out = {}
    for k, cda in cases.items():
        d = q * cda
        out[k] = dict(drag=round(d, 1), lean_deg=round(math.degrees(math.atan(d / wt)), 1),
                      thrust_ratio=round(math.hypot(d, wt) / wt, 3))
    return dict(wind=w, q=round(q, 1), cases=out)


# ------------------------------------------------------------------ 9 configurations
def configs(lp, cr, vtol_wh):
    """The same mission (RD-3's camera and three packs) in four VTOL layouts. Mass changes
    against RD-3 v2 are estimates (ASSUMED parts, as in rd3q.py); cruise from Section 5."""
    m2 = rd3.mass()
    lift = Q.lift_mass()
    p_h = lp["hover"]["p_elec"]
    rows = {}
    # quadplane: as designed
    rows["quadplane"] = dict(mass=round(Q.mass(), 3), cd0=Q.CD0_Q, motors=5, servos=4,
                             note="separate lift and cruise motors; lift stops in cruise")
    # tailsitter (Ch 36's flying wing RD-3W turned on end): no tail, no booms, no cruise motor;
    # four 13-inch rotors on the wing and fins do both jobs; ~ -0.45 kg tail and boom, -0.2 cruise
    m_ts = m2 - 0.200 - 0.050 - 0.300 + 4 * (Q.LIFT_MOTOR["mass"] + 0.045) + 0.120
    rows["tailsitter"] = dict(mass=round(m_ts, 3), cd0=round(rd3.CD0 + 0.004, 4), motors=4, servos=2,
                              note="props big for hover, lightly loaded in cruise: eta ~0.55")
    # tilt-rotor (tri): two front motors tilt (+2 x 60 g mechanism and servo), one rear lift
    m_tr = m2 - 0.200 - 0.050 + 3 * (Q.LIFT_MOTOR["mass"] + 0.045) + 2 * 0.060 + 2 * 0.074 + 0.110
    rows["tilt-rotor (tri)"] = dict(mass=round(m_tr, 3), cd0=round(rd3.CD0 + 0.006, 4), motors=3, servos=6,
                                    note="front motors tilt and also cruise; tilt servos are flight-critical")
    # multirotor carrying the same camera and packs (an RD-2 scaled to 3.4 kg)
    m_mr = 0.270 + 0.924 + 0.120 + 0.70 + 4 * (Q.LIFT_MOTOR["mass"] + 0.045) + 0.30
    rows["multirotor"] = dict(mass=round(m_mr, 3), cd0=None, motors=4, servos=0,
                              note="no wing: hover power all flight")
    for k, r in rows.items():
        if k == "multirotor":
            # forward flight at 16 m/s costs about the hover power (induced falls, profile and
            # parasite rise: Ch 8's RD-2 curve is within ~10 % of hover between 5 and 12 m/s)
            p = p_h * (r["mass"] / Q.mass()) ** 1.5 * 1.05
            r["p16"] = round(p, 1)
        else:
            eta = 0.55 if k == "tailsitter" else (0.68 if k.startswith("tilt") else ETA_P)
            v = 16.0
            q = 0.5 * RHO0 * v * v
            cl = r["mass"] * G / (q * rd3.S)
            r["p16"] = round(q * rd3.S * (r["cd0"] + K * cl * cl) * v / (eta * ETA_ME), 1)
        # VTOL energy with its reserve (Section 4) for the winged layouts; a multirotor's
        # climb and descent are part of its flight at about its cruise power
        use = (1 - Q.RESERVE) * Q.E_WH - (0.0 if k == "multirotor" else vtol_wh)
        r["endurance16"] = round(use / r["p16"] * 60, 1)
        r["hectares"] = survey_area(r["endurance16"]) if r["endurance16"] > 6 else 0
    return rows


def main():
    OUT.mkdir(exist_ok=True)
    m = Q.mass()
    res = dict(mass=round(m, 3), mass_v2=round(rd3.mass(), 3), lift_g=round(Q.lift_mass() * 1000),
               lift_parts=[(p[0], round(p[1] * 1000)) for p in Q.LIFT_PARTS],
               arms=dict(d_min=round(Q.D_ARM_MIN, 3), d=Q.D_ARM, x_front=round(Q.X_FRONT, 3),
                         x_rear=round(Q.X_REAR, 3), y=Q.Y_BOOM),
               battery_x=round(Q.battery_x(), 3), inertia=[round(i, 4) for i in Q.inertia()],
               inertia_v2=[round(i, 4) for i in rd3.inertia()],
               drag_items=[(n, round(a, 5)) for n, a in Q.DRAG_ITEMS], dcd0=round(Q.DCD0, 4),
               cd0_q=round(Q.CD0_Q, 4))
    res["fit"] = fit()
    res["props"] = props(m)
    lp = lift_power(m)
    res["lift"] = lp
    res["kv_scan"] = kv_scan(m)
    en = vtol_energy(lp)
    res["vtol_energy"] = en
    cr, curves, _ = cruise(en["total_wh"])
    res["cruise"] = cr
    res["wing"] = wing_loads()
    res["booms"] = booms(lp)
    res["wind"] = hover_wind(m)
    res["configs"] = configs(lp, cr, en["total_wh"])
    # CG band in hover: thrust split front/rear at the CG limits (R36: 64 and 89 mm)
    res["cg_split"] = {f"{int(cg * 1000)}": round((Q.D_ARM + (cg - Q.CG)) / (2 * Q.D_ARM), 3)
                       for cg in (rd3.CG_FWD, rd3.CG_NOM, rd3.CG_AFT)}
    (OUT / "sizing.json").write_text(json.dumps(res, indent=1))
    np.savez(OUT / "sizing.npz", v=np.linspace(9.0, 26.0, 341),
             **{k.replace(" ", "_").replace(",", ""): v for k, v in curves.items()})
    for k in ("mass", "lift_g", "arms", "battery_x", "inertia", "dcd0", "cd0_q"):
        print(k, res[k])
    for k in ("fit", "props", "kv_scan", "lift", "vtol_energy", "cruise", "wing", "booms", "wind", "configs",
              "cg_split"):
        print(k, json.dumps(res[k])[:900])


if __name__ == "__main__":
    main()
