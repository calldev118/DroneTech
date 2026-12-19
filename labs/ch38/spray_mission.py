"""Lab 38.1: planning a spraying job on a real-shaped field, from lines to the day's work.

Run:  tools/sitl/venv/bin/python labs/ch38/spray_mission.py        (about 10 s; shapely)

Chapter 35 made the sprayer itself right (pump scaled with speed, off in the turns,
run-out past the ends, tank at the CG, tuned full and empty). This lab plans the job the
way the Ministry of Agriculture's drone SOP (15 December 2021) asks:
1. Lines: which direction to fly over an irregular five-sided field so that the drone
   turns least ("Confirm the flying route was reasonable to minimize turn around").
2. Edge buffer: how far inside the boundary the spray must stop, set by the drone's
   position accuracy ("The GPS accuracy of the drone ... shall be utilized to define the
   safety/buffer margin"), and how much of a small field that leaves unsprayed.
3. Sorties: where the tank runs dry, so the drone returns to refill and resumes at that
   point ("Return to Home (RTH) on empty tank and auto mission restart").
4. The day: energy per sortie for a drone whose mass falls as it sprays, batteries per
   tank, hectares a day, and how many batteries keep the charger up with the flying.
5. Money: cost per acre and the acres a year that pay for the drone.
The sprayer is Chapter 35's 10 L drone (25 kg full, 15 kg empty, ASSUMED there).
Writes results/spray.json and results/spray.npz (Worked examples 38.1 to 38.3, 38.19; Table 38.1, Figures 38.3, 38.11).
"""

import json
import math
from pathlib import Path

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, Polygon

OUT = Path(__file__).resolve().parent / "results"
FIELD = Polygon([(0, 0), (118, -6), (131, 40), (64, 71), (-4, 52)])   # m, 0.793 ha
HOME = (-12.0, 20.0)                    # take-off and refill point, beside the field
SWATH, V, DOSE, TANK = 4.0, 5.0, 25.0, 10.0          # m, m/s, L/ha, L (Chapter 35)
Q = DOSE * V * SWATH * 60 / 10_000                   # 3.0 L/min
T_TURN = 7.0                            # s per end-of-line turn: slow, swing, speed up
V_FERRY = 8.0                           # m/s to and from the refill point (ASSUMED)
T_REFILL, T_SWAP = 120.0, 60.0          # s, tank refill and battery swap (ASSUMED)
# position error (95 %, horizontal) of three kinds of receiver, ASSUMED typical values
GNSS = {"standalone GNSS": 2.5, "SBAS (GAGAN)": 1.5, "RTK": 0.05}
MARGIN = 0.5                            # m added to the 95 % error (ASSUMED)
# power: momentum theory for 4 rotors of 0.76 m, figure of merit 0.65, motor and ESC 0.80
ROTOR_D, N_ROT, FM, ETA = 0.76, 4, 0.65, 0.80
M_FULL, M_EMPTY = 25.0, 15.0
E_BATT = 0.80 * 44.4 * 16.0             # Wh usable: 12S 16 Ah pack to 20 % (ASSUMED)
T_CHARGE = 40.0 * 60                    # s to recharge one pack (ASSUMED)
T_FIELD = 20.0 * 60                     # s per field: travel, mixing, marking (ASSUMED)


def lines(poly, heading_deg, buffer_m):
    """Spray passes over poly (after the inner buffer) at heading, SWATH apart."""
    inner = poly.buffer(-buffer_m, join_style=2)
    if inner.is_empty:
        return [], inner
    c = inner.centroid
    rot = affinity.rotate(inner, -heading_deg, origin=c)
    x0, y0, x1, y1 = rot.bounds
    out = []
    y = y0 + SWATH / 2
    k = 0
    while y < y1:
        seg = rot.intersection(LineString([(x0 - 1, y), (x1 + 1, y)]))
        parts = [seg] if seg.geom_type == "LineString" else list(getattr(seg, "geoms", []))
        for p in parts:
            if p.length < 0.5:
                continue
            a, b = list(p.coords)[0], list(p.coords)[-1]
            if k % 2:
                a, b = b, a
            A = affinity.rotate(LineString([a, b]), heading_deg, origin=c)
            out.append(np.array(A.coords))
        y += SWATH
        k += 1
    return out, inner


def route(passes):
    """Time and distance for passes flown in order (turns between them)."""
    spray = sum(np.linalg.norm(p[1] - p[0]) for p in passes)
    link = sum(np.linalg.norm(passes[i + 1][0] - passes[i][1]) for i in range(len(passes) - 1))
    t = spray / V + link / V + T_TURN * (len(passes) - 1)
    return dict(passes=len(passes), spray_m=spray, link_m=link, time_s=t)


def heading_scan(buffer_m):
    rows = []
    for h in range(0, 180, 5):
        ps, _ = lines(FIELD, h, buffer_m)
        r = route(ps)
        r["heading"] = h
        rows.append(r)
    return rows


def buffer_table():
    out = {}
    for name, e95 in GNSS.items():
        b = e95 + MARGIN
        row = {}
        for ha in (0.2, 0.4, 1.0, 2.0):
            s = math.sqrt(ha * 10_000)
            sq = Polygon([(0, 0), (s, 0), (s, s), (0, s)])
            row[f"{ha} ha"] = round(100 * (1 - sq.buffer(-b, join_style=2).area / sq.area), 1)
        row["field"] = round(100 * (1 - FIELD.buffer(-b, join_style=2).area / FIELD.area), 1)
        row["buffer_m"] = round(b, 2)
        out[name] = row
    return out


def hover_power(m):
    """Electrical hover power (W) by momentum theory: P = W^1.5 / (FM eta sqrt(2 rho A))."""
    A = N_ROT * math.pi * ROTOR_D ** 2 / 4
    W = m * 9.81
    return W ** 1.5 / (FM * ETA * math.sqrt(2 * 1.225 * A))


def sorties(passes):
    """Walk the passes; the tank runs dry after TANK litres: return, refill, resume there."""
    flow_per_m = Q / 60 / V                              # L per metre sprayed
    left, cuts, legs = TANK, [], []
    pos = np.array(HOME)
    t_leg, e_leg, m = 0.0, 0.0, M_FULL
    d0 = np.linalg.norm(passes[0][0] - pos)
    t_leg += d0 / V_FERRY
    e_leg += hover_power(m) * d0 / V_FERRY
    for i, p in enumerate(passes):
        a, b = p
        L = np.linalg.norm(b - a)
        u = (b - a) / L
        s = 0.0
        while s < L - 1e-9:
            can = left / flow_per_m
            step = min(L - s, can)
            # mass falls 1 kg per litre while spraying: integrate power over the step
            n = max(int(step), 1)
            for k in range(n):
                mm = m - (k + 0.5) * (step / n) * flow_per_m
                e_leg += hover_power(mm) * (step / n) / V
            m -= step * flow_per_m
            left -= step * flow_per_m
            t_leg += step / V
            s += step
            if left <= 1e-9:
                here = a + u * s
                back = np.linalg.norm(here - HOME)
                t_leg += back / V_FERRY
                e_leg += hover_power(M_EMPTY) * back / V_FERRY
                legs.append(dict(time_s=t_leg, wh=e_leg / 3600))
                cuts.append(here.tolist())
                left, m = TANK, M_FULL
                t_leg = back / V_FERRY
                e_leg = hover_power(M_FULL) * back / V_FERRY
        if i < len(passes) - 1:
            t_leg += T_TURN
            e_leg += hover_power(m) * T_TURN
    back = np.linalg.norm(passes[-1][1] - HOME)
    t_leg += back / V_FERRY
    e_leg += hover_power(m) * back / V_FERRY
    legs.append(dict(time_s=t_leg, wh=e_leg / 3600, litres=TANK - left))
    return legs, cuts


def day(legs, area_ha, hours=6.0):
    """The job on this field, then a day of such fields: each field also costs T_FIELD
    (drive there, mix, mark the boundary, tell the farmer). Packs and chargers needed."""
    t_fly = sum(L["time_s"] for L in legs)
    wh = sum(L["wh"] for L in legs)
    packs_used = wh / E_BATT
    t_job = t_fly + T_REFILL * (len(legs) - 1) + T_SWAP * max(math.ceil(packs_used) - 1, 0)
    p_avg = wh * 3600 / t_fly                            # W while flying
    t_cycle = t_job + T_FIELD
    fields_h = 3600 / t_cycle
    packs_h = packs_used * fields_h                      # packs emptied per hour
    chargers = math.ceil(packs_h * T_CHARGE / 3600)
    return dict(fly_min=round(t_fly / 60, 1), job_min=round(t_job / 60, 1),
                wh=round(wh, 1), packs_used=round(packs_used, 2), p_avg_w=round(p_avg),
                pack_flight_min=round(E_BATT * 3600 / p_avg / 60, 1),
                ha_per_h_field=round(area_ha / (t_job / 3600), 2),
                ha_per_day=round(area_ha * fields_h * hours, 1),
                acres_per_day=round(area_ha * fields_h * hours / 0.4047, 1),
                fields_per_day=round(fields_h * hours, 1), packs_per_h=round(packs_h, 2),
                chargers=chargers, packs_in_rotation=chargers + 2)


def money(acres_year, price=10.0e5, subsidy=0.0, fee=400.0):
    """Cost per acre (Rs) for a drone used acres_year a year. Everything here is ASSUMED:
    price Rs 10 lakh with four packs, five years' life, packs Rs 0.6 lakh each lasting 2
    years; pilot and helper Rs 30,000 a month together; travel and generator fuel Rs 60
    an acre; insurance and repairs 8 % of the price a year."""
    own = price * (1 - subsidy)
    fixed = own / 5 + 4 * 0.6e5 / 2 + 0.08 * price + 12 * 30_000
    per_acre = fixed / acres_year + 60.0
    breakeven = fixed / (fee - 60.0)
    return dict(cost_per_acre=round(per_acre), fixed_per_year=round(fixed),
                breakeven_acres=round(breakeven), fee=fee)


def main():
    OUT.mkdir(exist_ok=True)
    b_std = GNSS["standalone GNSS"] + MARGIN
    scan = heading_scan(b_std)
    best = min(scan, key=lambda r: r["time_s"])
    worst = max(scan, key=lambda r: r["time_s"])
    ps, inner = lines(FIELD, best["heading"], b_std)
    ps_rtk, inner_rtk = lines(FIELD, best["heading"], GNSS["RTK"] + MARGIN)
    legs, cuts = sorties(ps)
    legs_rtk, cuts_rtk = sorties(ps_rtk)
    area = inner.area / 1e4
    area_rtk = inner_rtk.area / 1e4
    d = day(legs, area)
    d_rtk = day(legs_rtk, area_rtk)
    res = dict(
        field=dict(area_ha=round(FIELD.area / 1e4, 3), perimeter_m=round(FIELD.length, 1),
                   flow_l_min=round(Q, 2), ha_per_min=round(V * SWATH * 60 / 1e4, 3)),
        headings=dict(best=best["heading"], best_passes=best["passes"],
                      best_min=round(best["time_s"] / 60, 2), worst=worst["heading"],
                      worst_passes=worst["passes"], worst_min=round(worst["time_s"] / 60, 2)),
        buffers=buffer_table(),
        sprayed=dict(standalone_ha=round(area, 3), rtk_ha=round(area_rtk, 3),
                     standalone_l=round(area * DOSE, 1), rtk_l=round(area_rtk * DOSE, 1)),
        power=dict(full_w=round(hover_power(M_FULL)), empty_w=round(hover_power(M_EMPTY)),
                   ratio=round(hover_power(M_FULL) / hover_power(M_EMPTY), 2),
                   e_batt_wh=round(E_BATT, 1)),
        legs=[{k: round(v, 2) for k, v in L.items()} for L in legs],
        legs_rtk=[{k: round(v, 2) for k, v in L.items()} for L in legs_rtk],
        cuts=[[round(c, 1) for c in p] for p in cuts],
        day=d, day_rtk=d_rtk,
        money={str(a): money(a) for a in (300, 600, 1000, 1500, 2000)},
        money_didi={str(a): money(a, subsidy=0.8) for a in (300, 600, 1000)},
    )
    (OUT / "spray.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(
        OUT / "spray.npz", field=np.array(FIELD.exterior.coords),
        inner=np.array(inner.exterior.coords), inner_rtk=np.array(inner_rtk.exterior.coords),
        passes=np.array([np.r_[p[0], p[1]] for p in ps]), cuts=np.array(cuts),
        home=np.array(HOME), scan=np.array([[r["heading"], r["time_s"], r["passes"]]
                                            for r in scan]))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
