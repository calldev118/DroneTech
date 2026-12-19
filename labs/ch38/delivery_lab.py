"""Lab 38.4: RD-3Q as a medical delivery drone: payload against range, wind, and a fleet.

Run:  tools/venv/bin/python labs/ch38/delivery_lab.py        (about 5 s)

RD-3Q (Chapter 37) gives up its 270 g mapping camera for a payload bay with a release
(120 g, ASSUMED) inside the fuselage, so the box adds no drag (a box hung outside would).
1. How heavy a box? Not the wing but the lift motors decide: R240 keeps the thrust at
   least 1.8 times the weight at 20 % charge (74.1 N with 800 KV, Lab 37.2). Taking a
   pack out frees mass for payload, but the other packs then carry the lift motors'
   full-throttle current: 43 A a cell with two packs (the P45B's limit is 45 A).
2. How far? Out and back at 16 m/s with Chapter 37's cruise model, both VTOL cycles
   (landing at the clinic and taking off again) and a 20 % reserve, scaled with mass.
3. Wind: the out-and-back factor 1 - (w/V)^2 of R39.
4. A hub and eight health centres (ASSUMED distances): trips a day, drones needed, and
   the time saved against a motorcycle on the road.
Writes results/delivery.json and results/delivery.npz (Worked examples 38.9 to 38.11, Figure 38.9).
"""

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch37"))
import rd3q as Q  # noqa: E402
import rd3q_sizing as SZ  # noqa: E402

OUT = HERE / "results"
G = Q.G
M_Q = Q.mass()                                   # 4.146 kg with the camera
CAMERA, BAY = 0.270, 0.120                       # kg out, kg in (bay and release, ASSUMED)
PACK_KG, PACK_WH = Q.BATTERY[1] / 3, 64.8
T20 = 4 * 18.53                                  # N, four lift motors at 20 % charge (Lab 37.2)
I_FULL20 = 86.6                                  # A from the packs at full throttle, 20 %
TW_MIN = 1.8                                     # R240
VTOL_WH = 9.4                                    # Wh per take-off + landing pair at 4.146 kg
V = 16.0
HUB = {"PHC A": 6, "PHC B": 9, "PHC C": 11, "PHC D": 14, "PHC E": 17, "PHC F": 20,
       "PHC G": 23, "PHC H": 25}                 # km in a straight line (ASSUMED)
TRIPS = 2                                        # deliveries a day to each (ASSUMED)
T_TURN = 10 * 60                                 # s on the ground at the hub per trip
HOURS, UTIL = 10.0, 0.7                          # flying day and usable fraction (ASSUMED)
ROAD_FACTOR, V_ROAD = 1.4, 25.0                  # road km per straight km, km/h (ASSUMED)


def mass(payload, packs=3):
    return M_Q - CAMERA + BAY + payload - (3 - packs) * PACK_KG


def payload_max(packs=3):
    """Largest payload keeping T/W >= 1.8 at 20 % charge."""
    return T20 / (TW_MIN * G) - mass(0.0, packs)


def radius(payload, packs=3, wind=0.0, land=True):
    """Out-and-back radius (km) at 16 m/s. Landing at the clinic costs a second VTOL pair;
    lowering on a line instead costs 40 s of hover (ASSUMED) and one pair."""
    m = mass(payload, packs)
    s = (m / M_Q) ** 1.5                                  # hover power goes as m^1.5
    vtol = (2 * VTOL_WH if land else VTOL_WH + 40 * 424.0 / 3600) * s
    p, _ = SZ.perf(m, Q.CD0_Q, e_wh=packs * PACK_WH, vtol_wh=vtol)
    r = p["endurance16"] * 60 * V / 2 / 1000
    return r * (1 - (wind / V) ** 2), p


def trips():
    rows, total = [], 0.0
    for name, d in HUB.items():
        t = 2 * d * 1000 / V + 2 * 76 + T_TURN            # 76 s per VTOL pair (Lab 37.2)
        road = ROAD_FACTOR * d / V_ROAD * 60
        rows.append(dict(name=name, km=d, flight_min=round((2 * d * 1000 / V) / 60 / 2, 1),
                         trip_min=round(t / 60, 1), road_min=round(road, 1)))
        total += TRIPS * t
    drones = math.ceil(total / (HOURS * 3600 * UTIL))
    return rows, dict(hours_needed=round(total / 3600, 1), drones=drones,
                      deliveries=TRIPS * len(HUB))


def main():
    OUT.mkdir(exist_ok=True)
    cases = {}
    for packs in (3, 2, 1):
        pm = payload_max(packs)
        i_cell = I_FULL20 / packs
        r0, p0 = radius(0.0, packs)
        rm, pmx = radius(max(pm, 0.0), packs)
        cases[f"{packs} packs"] = dict(
            mass_empty=round(mass(0.0, packs), 3), payload_max=round(pm, 3),
            i_cell_full=round(i_cell, 1), cell_ok=i_cell <= 45.0,
            radius_empty=round(r0, 1), radius_full=round(rm, 1),
            p16_full=pmx["p16"], v_stall_full=pmx["v_stall"])
    curve = {}
    for packs in (3, 2):
        pl = np.linspace(0, payload_max(packs), 30)
        curve[packs] = np.array([[x, radius(x, packs)[0]] for x in pl])
    wind = {str(w): round(radius(0.2, 3, wind=w)[0], 1) for w in (0, 4, 6, 8, 10)}
    winch = round(radius(0.2, 3, land=False)[0], 1)
    rows, fleet = trips()
    res = dict(mass_q=round(M_Q, 3), t20=round(T20, 1), m_max=round(T20 / (TW_MIN * G), 3),
               pack_kg=round(PACK_KG, 3), cases=cases, wind_radius_200g=wind,
               winch_radius_200g=winch, land_radius_200g=round(radius(0.2, 3)[0], 1),
               trips=rows, fleet=fleet,
               idrone=dict(km=15, min_at_16=round(15000 / V / 60, 1)))
    (OUT / "delivery.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "delivery.npz", c3=curve[3], c2=curve[2])
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
