"""Lab 45.1: the frontiers in numbers.

Four short calculations behind Section 45.1, each with RD-2 or a real class of
aircraft, each a model with its assumptions written next to it.

  energy    RD-2's hover endurance at R1's 2,000 g with today's Li-ion pack, a
            silicon-anode pack and a hydrogen fuel-cell system (momentum theory,
            figure of merit 0.65 as R29/R74, drive efficiency 0.80, ASSUMED).
  disc      hover power per newton against disc loading, for RD-2 and for classes
            of crewed aircraft (helicopter, multirotor air taxi, tilt-rotor, ducted
            fans): why air taxis hover so expensively and fly on wings.
  utm       strategic deconfliction: N flights an hour over a 10 km square at one
            height band, 50 m separation (ASSUMED), all from one hub or between
            random points; conflicts found before take-off and removed by delaying
            departures in 30 s steps, first come first served.
  radar     detection range against radar cross-section (range ~ sigma^(1/4)).

Run: tools/venv/bin/python labs/ch45/frontiers.py   (about a minute)
Writes results/frontiers.json.
"""
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
G = 9.807
RHO = 1.225

# ------------------------------------------------------------------ RD-2
M_STUDY = 1.9016          # kg, study build (Lab 43.3)
M_PACK = 0.641            # kg, two 4S1P P45B packs + lead (Ch 43 BOM)
E_PACK = 8 * 3.6 * 4.5    # Wh: 8 cells x 3.6 V x 4.5 Ah = 129.6 Wh
R_PROP = 0.127            # m, 10-inch propeller
A_DISC = 4 * math.pi * R_PROP ** 2
FM = 0.65                 # propeller figure of merit (R29, R74)
ETA = 0.80                # motor x ESC (ASSUMED)
USABLE = 0.80             # fraction of the energy used before landing (R73's 20 % reserve)
M_LIMIT = 2.000           # kg, R1


def hover_power(m, area=A_DISC, fm=FM, eta=ETA):
    """Electrical hover power, W: momentum theory with a figure of merit."""
    w = m * G
    return w ** 1.5 / math.sqrt(2 * RHO * area) / fm / eta


# Energy stores (pack or system level). "fixed_kg_per_w": mass that does not
# grow with flight time (fuel-cell stack and balance of plant, buffer battery).
STORES = {
    "Li-ion 21700 (RD-2 today)": dict(wh_kg=E_PACK / M_PACK, fixed_kg_per_w=0.0,
                                      fixed_kg=0.0, src="RD-2's packs: 129.6 Wh, 641 g"),
    "LiPo 4S": dict(wh_kg=150.0, fixed_kg_per_w=0.0, fixed_kg=0.0,
                    src="ASSUMED typical pack"),
    "Silicon-anode Li-ion": dict(wh_kg=450.0 * 0.85, fixed_kg_per_w=0.0, fixed_kg=0.0,
                                 src="cell 450 Wh/kg (Amprius SiCore, rated); pack 85 % "
                                     "of cell (ASSUMED)"),
    "Hydrogen fuel cell": dict(wh_kg=33330 * 0.05 * 0.50, fixed_kg_per_w=1 / 800,
                               fixed_kg=0.10,
                               src="H2 33.3 kWh/kg; tank 5 % H2 by mass, stack 50 % "
                                   "efficient, 800 W/kg stack, 100 g buffer battery "
                                   "(all ASSUMED)"),
}


def endurance(store, m_total=M_LIMIT, m_rest=M_STUDY - M_PACK):
    """Minutes of hover at m_total when everything except the energy store is fixed."""
    p = hover_power(m_total)
    fixed = store["fixed_kg"] + store["fixed_kg_per_w"] * 1.3 * p   # 30 % power margin
    m_e = m_total - m_rest - fixed
    if m_e <= 0:
        return 0.0, p, fixed, m_e
    wh = m_e * store["wh_kg"] * USABLE
    return wh / p * 60, p, fixed, m_e


def energy():
    p_study = hover_power(M_STUDY)
    r193 = 14.99 * 14.4                      # Lab 31's frame-file current x 4S nominal
    rows = {}
    for name, s in STORES.items():
        t, p, fixed, m_e = endurance(s)
        rows[name] = dict(wh_kg=round(s["wh_kg"], 1), minutes=round(t, 1),
                          fixed_g=round(fixed * 1000), store_g=round(m_e * 1000),
                          src=s["src"])
    # Mass of the energy system to hover t minutes at RD-2's 2 kg power, and the hover
    # time beyond which hydrogen is lighter (its fixed stack mass is paid back).
    p = hover_power(M_LIMIT)
    h2 = STORES["Hydrogen fuel cell"]
    fixed = h2["fixed_kg"] + h2["fixed_kg_per_w"] * 1.3 * p
    cross = {}
    for name in ("Li-ion 21700 (RD-2 today)", "Silicon-anode Li-ion"):
        e_b, e_h = STORES[name]["wh_kg"], h2["wh_kg"]
        t_h = fixed * e_b * e_h * USABLE / (p * (e_h - e_b))
        cross[name] = round(t_h * 60, 1)
    # tank mass fraction (H2 / tank) at which hydrogen only equals today's Li-ion at 2 kg
    t_li = rows["Li-ion 21700 (RD-2 today)"]["minutes"]
    m_h2sys = M_LIMIT - (M_STUDY - M_PACK) - fixed
    need_wh_kg = t_li / 60 * p / USABLE / m_h2sys
    tank_parity_pct = round(need_wh_kg / (33330 * 0.50) * 100, 2)
    curve = {}
    for t_min in (10, 20, 30, 45, 60, 90, 120):
        wh = p * t_min / 60 / USABLE
        curve[str(t_min)] = {k: round(1000 * (wh / v["wh_kg"] + v["fixed_kg"] +
                                              v["fixed_kg_per_w"] * 1.3 * p))
                             for k, v in STORES.items()}
    return dict(p_study_w=round(p_study, 1), p_r193_w=round(r193, 1),
                p_2kg_w=round(hover_power(M_LIMIT), 1),
                pack_wh_kg=round(E_PACK / M_PACK, 1), stores=rows,
                h2_fixed_g=round(fixed * 1000), crossover_min=cross,
                h2_tank_parity_pct=tank_parity_pct, mass_g_for_minutes=curve)


# ------------------------------------------------------------------ disc loading
CLASSES = {   # (mass kg, total rotor area m^2, FM), all ASSUMED unless noted
    "RD-2": (M_STUDY, A_DISC, FM),
    "Helicopter (R44 class)": (1134.0, math.pi * 5.03 ** 2, 0.70),
    "Multirotor air taxi": (600.0, 600.0 * G / 400.0, 0.65),
    "Tilt-rotor air taxi": (2400.0, 2400.0 * G / 1000.0, 0.70),
    "Ducted-fan jet": (3000.0, 3000.0 * G / 3000.0, 0.75),
}


def disc():
    rows = {}
    for name, (m, a, fm) in CLASSES.items():
        dl = m * G / a
        pw = math.sqrt(dl / (2 * RHO)) / fm               # shaft W per N of weight
        rows[name] = dict(mass_kg=m, dl_n_m2=round(dl, 1), w_per_n=round(pw, 2),
                          hover_kw=round(pw * m * G / 1000, 2))
    # air-taxi hover energy for a 2-minute hover at each end (take-off and landing)
    taxi = rows["Multirotor air taxi"]
    taxi_kwh = round(taxi["hover_kw"] / 0.85 * 4 / 60, 2)   # 2 x 2 min, drive 85 %
    return dict(classes=rows, taxi_hover_kwh_4min=taxi_kwh)


# ------------------------------------------------------------------ UTM
def closest(a, b, sep):
    """Do two straight constant-speed flights come within sep metres?
    a, b: (x0, y0, x1, y1, t0, t1)."""
    t_lo, t_hi = max(a[4], b[4]), min(a[5], b[5])
    if t_lo >= t_hi:
        return False
    def pos(f, t):
        u = (t - f[4]) / (f[5] - f[4])
        return np.array([f[0] + u * (f[2] - f[0]), f[1] + u * (f[3] - f[1])])
    p0 = pos(a, t_lo) - pos(b, t_lo)
    p1 = pos(a, t_hi) - pos(b, t_hi)
    d = p1 - p0
    dd = d @ d
    s = 0.0 if dd == 0 else min(max(-(p0 @ d) / dd, 0.0), 1.0)
    return np.linalg.norm(p0 + s * d) < sep


def utm(n_list=(10, 25, 50, 100, 200, 400), side=10000.0, speed=15.0, sep=50.0,
        slot=30.0, runs=5, seed=45):
    """Two layouts: every flight leaves one hub (a delivery warehouse), or flies
    between two random points (spread-out operators)."""
    rng = np.random.default_rng(seed)
    out = {}
    for mode in ("hub", "p2p"):
        res = {}
        for n in n_list:
            conf, near_dep, delays = [], [], []
            for _ in range(runs):
                hub = np.array([side / 2, side / 2])
                flights = []
                for k in range(n):
                    a = hub if mode == "hub" else rng.uniform(0, side, 2)
                    b = rng.uniform(0, side, 2)
                    t0 = rng.uniform(0, 3600)
                    flights.append((a[0], a[1], b[0], b[1], t0,
                                    t0 + np.linalg.norm(b - a) / speed))
                c = d30 = 0
                for i in range(n):
                    for j in range(i + 1, n):
                        if closest(flights[i], flights[j], sep):
                            c += 1
                            d30 += abs(flights[i][4] - flights[j][4]) < 30
                conf.append(c)
                near_dep.append(d30)
                # first come, first served: delay each new intent until it is clear
                accepted, delay = [], []
                for f in sorted(flights, key=lambda f: f[4]):
                    dt = 0.0
                    while dt < 1800 and any(
                            closest((f[0], f[1], f[2], f[3], f[4] + dt, f[5] + dt), g, sep)
                            for g in accepted):
                        dt += slot
                    accepted.append((f[0], f[1], f[2], f[3], f[4] + dt, f[5] + dt))
                    delay.append(dt)
                delays.append(delay)
            d = np.concatenate([np.array(x) for x in delays])
            pairs = n * (n - 1) / 2
            res[str(n)] = dict(conflicts=round(float(np.mean(conf)), 1),
                               per_pair=round(float(np.mean(conf) / pairs), 5),
                               departing_30s_pct=round(100 * sum(near_dep) /
                                                       max(sum(conf), 1), 1),
                               delayed_pct=round(float(np.mean(d > 0) * 100), 1),
                               mean_delay_s=round(float(d.mean()), 1),
                               max_delay_s=round(float(d.max()), 1))
        out[mode] = res
    return out


# ------------------------------------------------------------------ radar
def radar(r_ref_km=10.0, sigma_ref=1.0):
    """Radar range equation: received power ~ sigma / R^4, so for the same
    threshold R ~ sigma^(1/4)."""
    targets = {"light aircraft": 2.0, "car": 10.0, "RD-2 class drone": 0.01,
               "micro drone": 0.001, "large bird": 0.01}
    return {k: round(r_ref_km * (s / sigma_ref) ** 0.25, 2) for k, s in targets.items()}


def main():
    res = dict(energy=energy(), disc=disc(), utm=utm(), radar=radar())
    for k, v in res.items():
        print(k, json.dumps(v)[:900])
    RES.mkdir(exist_ok=True)
    (RES / "frontiers.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
