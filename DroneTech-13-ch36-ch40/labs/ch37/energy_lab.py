"""Lab 37.6: size and energy: micro drones, hybrids, hydrogen and the sun.

Run:  tools/venv/bin/python labs/ch37/energy_lab.py      (under 2 s)

1. Scaling: a multirotor shaped like RD-2, made k times bigger or smaller. Mass ~ k^3,
   disc area ~ k^2, hover power ~ k^3.5, battery energy ~ k^3, so endurance ~ k^-0.5 at the
   same figure of merit; angular acceleration ~ 1/k. Then the figure of merit falls at small
   size (low Reynolds number), which takes back most of the endurance gain.
2. Energy sources for a heavy multirotor drawing 1.5 kW: battery, hydrogen fuel cell and a
   petrol engine-generator, mass of the whole system against flight time.
3. Solar power on RD-3's wing over Delhi on 21 June and 21 December (clear sky): when can
   the sun alone keep it flying, and what would the night cost?
Writes results/energy.json and results/energy.npz (Worked examples 37.20 to 37.22,
Figure 37.17). Every efficiency and specific mass not measured in this book is marked
ASSUMED: they set the crossover times, not the shape of the result.
"""
import json
import math
from pathlib import Path

import numpy as np

import rd3q as Q

rotor, rd3 = Q.rotor, Q.rd3
HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO, NU = rotor.G, rotor.RHO0, rotor.NU0


# ------------------------------------------------------------------ 1 scaling
def scaling():
    """RD-2 (Ch 7 and 14): 1.902 kg, four 10-inch props, FM 0.69, hover 4,983 rpm,
    two 64.8 Wh packs. k scales every length."""
    m0, d0, fm0, rpm0, e0 = 1.9016, rotor.RD2_D, 0.69, 4983.0, 129.6
    rows = []
    for k in (0.3, 0.5, 0.75, 1.0, 1.5, 2.0):
        m, d = m0 * k ** 3, d0 * k
        a = 4 * math.pi * d * d / 4
        p_ideal = (m * G) ** 1.5 / math.sqrt(2 * RHO * a)
        # same disc loading per k^1 and same tip Mach? Use hover rpm from momentum theory:
        # T ~ rho n^2 D^4 CT with CT fixed -> n ~ sqrt(m / D^4) ~ k^-0.5
        rpm = rpm0 * k ** -0.5
        re = _re75(rpm, d)
        rows.append(dict(k=k, mass_kg=round(m, 3), prop_in=round(d / 0.0254, 1),
                         disc_loading=round(m * G / a, 1), p_ideal_w=round(p_ideal, 1),
                         w_per_kg_ideal=round(p_ideal / m, 1), rpm=round(rpm),
                         re75=round(re), endurance_same_fm=round(k ** -0.5, 3),
                         ang_acc_rel=round(1 / k, 2)))
    return rows


# figure of merit against Reynolds number at 75 % radius (chord ~8 % of D, as in scaling()):
# RD-2's 10-inch props (Ch 7: 0.69 at 4,983 rpm), RD-3Q's APC 13 x 6.5 E (Lab 37.2: 0.79 at
# 5,056 rpm), and a small-propeller value (ASSUMED 0.50 near Re 15,000, 2- to 3-inch props).
def _re75(rpm, d):
    return (2 * math.pi * rpm / 60 * 0.75 * d / 2) * (0.08 * d) / NU


FM_RE = [(15000.0, 0.50), (_re75(4983.0, rotor.RD2_D), 0.69), (_re75(5056.0, Q.D_LIFT), 0.79)]


def fm_at(re):
    x = [math.log(r) for r, _ in FM_RE]
    return float(np.interp(math.log(re), x, [f for _, f in FM_RE]))


def scaling_with_fm(rows):
    base = rows[[r["k"] for r in rows].index(1.0)]
    fm_b = fm_at(base["re75"])
    for r in rows:
        f = fm_at(r["re75"])
        r["fm"] = round(f, 3)
        r["endurance_rel"] = round(r["endurance_same_fm"] * f / fm_b, 3)
    return rows


# ------------------------------------------------------------------ 2 energy sources
PACK_WH_KG = 3 * 64.8 / 0.924                # 210 Wh/kg: RD-3's P45B packs (Ch 12, R65)
H2_KWH_KG, PETROL_KWH_KG = 33.3, 12.2        # lower heating values (physics)
FC_EFF, FC_KW_PER_KG, TANK_H2_FRAC = 0.50, 0.5, 0.05      # ASSUMED fuel cell system
GEN_EFF, GEN_KG_PER_KW, FUEL_TANK = 0.18, 2.0, 0.15       # ASSUMED engine-generator
BUFFER_KG = 0.5                              # ASSUMED buffer battery for peaks (both)


def sources(p_kw=1.5):
    hours = np.linspace(0.1, 6.0, 120)
    e = p_kw * hours                                        # kWh delivered
    batt = e * 1000 / PACK_WH_KG
    h2 = p_kw / FC_KW_PER_KG + BUFFER_KG + e / FC_EFF / H2_KWH_KG / TANK_H2_FRAC
    gen = p_kw * GEN_KG_PER_KW + BUFFER_KG + e / GEN_EFF / PETROL_KWH_KG * (1 + FUEL_TANK)
    def cross(a, b):
        i = np.where(np.diff(np.sign(a - b)) != 0)[0]
        return round(float(hours[i[0]]), 2) if len(i) else None
    return dict(p_kw=p_kw, pack_wh_kg=round(PACK_WH_KG, 1),
                h2_beats_battery_after_h=cross(batt, h2), gen_beats_battery_after_h=cross(batt, gen),
                mass_at={f"{h:g} h": dict(battery=round(float(np.interp(h, hours, batt)), 1),
                                             hydrogen=round(float(np.interp(h, hours, h2)), 1),
                                             petrol=round(float(np.interp(h, hours, gen)), 1))
                         for h in (0.5, 1.0, 2.0, 4.0)}), (hours, batt, h2, gen)


# ------------------------------------------------------------------ 3 solar
LAT = 28.61                                   # Delhi
CELL_EFF, COVER, MPPT = 0.22, 0.80, 0.95      # ASSUMED flexible mono-Si on the wing


def sun(day_of_year, hour_solar, lat=LAT):
    dec = math.radians(23.44) * math.sin(2 * math.pi * (284 + day_of_year) / 365)
    ha = math.radians(15 * (hour_solar - 12))
    la = math.radians(lat)
    s = math.sin(la) * math.sin(dec) + math.cos(la) * math.cos(dec) * math.cos(ha)
    return math.asin(max(min(s, 1), -1))


def irradiance(elev):
    """Clear-sky Meinel model: direct normal 1353 x 0.7^(AM^0.678), global horizontal about
    1.1 x direct x sin(elevation) (10 % diffuse)."""
    if elev <= math.radians(1):
        return 0.0
    am = 1 / math.sin(elev)
    dni = 1353 * 0.7 ** (am ** 0.678)
    return 1.1 * dni * math.sin(elev)


def solar(p_cruise=69.6):
    out, curves = {}, {}
    for name, doy in (("21 June", 172), ("21 December", 355)):
        hrs = np.linspace(4, 20, 961)
        p = np.array([irradiance(sun(doy, h)) * rd3.S * COVER * CELL_EFF * MPPT for h in hrs])
        e_day = float(np.trapezoid(p, hrs))
        above = hrs[p >= p_cruise]
        night_h = 24 - float(np.sum(p > 0) * (hrs[1] - hrs[0]))
        need_night = p_cruise * night_h
        out[name] = dict(peak_w=round(float(p.max()), 1), day_wh=round(e_day, 0),
                         hours_self_powered=round(float(len(above) * (hrs[1] - hrs[0])), 2),
                         first=round(float(above.min()), 2) if len(above) else None,
                         last=round(float(above.max()), 2) if len(above) else None,
                         night_h=round(night_h, 1), night_wh=round(need_night, 0),
                         night_pack_kg=round(need_night / PACK_WH_KG, 2),
                         day_surplus_wh=round(e_day - p_cruise * (24 - night_h), 0))
        curves[name] = (hrs, p)
    return out, curves


def main():
    OUT.mkdir(exist_ok=True)
    sc = scaling_with_fm(scaling())
    src, (hours, batt, h2, gen) = sources()
    sol, curves = solar()
    res = dict(scaling=sc, sources=src, solar=sol,
               assumed=dict(fm_small=FM_RE[0], fuel_cell=(FC_EFF, FC_KW_PER_KG, TANK_H2_FRAC),
                            generator=(GEN_EFF, GEN_KG_PER_KW, FUEL_TANK), buffer_kg=BUFFER_KG,
                            solar=(CELL_EFF, COVER, MPPT)))
    (OUT / "energy.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "energy.npz", hours=hours, batt=batt, h2=h2, gen=gen,
                        sol_h=curves["21 June"][0], sol_jun=curves["21 June"][1],
                        sol_dec=curves["21 December"][1])
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
