"""Section 38.10: check the chapter's numbers against the sources and against each other.

   tools/venv/bin/python labs/ch38/check_tools.py      # a second (labs run once)

1  the spraying mission: lines, buffers, sorties, the day, the money (Lab 38.1)
2  the village survey: plan, matching, five anchors, DSM, DTM, volume (Lab 38.2)
3  inspection: crack standoffs, tower orbits, solar plant, standoff (Lab 38.3)
4  RD-3Q delivery: payload against packs, wind, the hub (Lab 38.4)
5  search: sweep width, coverage and POD, allocation (Lab 38.5)
6  the quotations and facts from the web used in the text
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def near(a, b, tol):
    return abs(a - b) <= tol


def spray():
    s = j("spray.json")
    f = s["field"]
    check("1 flow = dose x speed x swath / 166.7 = 3.0 L/min",
          near(25 * 5 * 4 / 166.67, f["flow_l_min"], 0.01))
    check("1 spraying rate 5 m/s x 4 m = 0.12 ha/min", near(5 * 4 * 60 / 1e4, f["ha_per_min"],
                                                            1e-3))
    h = s["headings"]
    check("1 best line direction needs fewer passes and less time",
          h["best_passes"] < h["worst_passes"] and h["best_min"] < h["worst_min"],
          f"{h['best_passes']} vs {h['worst_passes']} passes")
    for rx, b in s["buffers"].items():
        a = 1.0e4
        exact = 100 * (1 - (1 - 2 * b["buffer_m"] / math.sqrt(a)) ** 2)
        check(f"1 {rx}: 1 ha loss matches 1 - (1 - 2b/side)^2 and about 4b/sqrt(A)",
              near(exact, b["1.0 ha"], 0.1) and near(400 * b["buffer_m"] / 100, b["1.0 ha"],
                                                     0.5), f"{b['1.0 ha']} %")
    p = s["power"]
    check("1 hover power ratio full/empty = (25/15)^1.5", near((25 / 15) ** 1.5, p["ratio"],
                                                               0.01))
    legs = s["legs"]
    check("1 the first sortie empties the 10 L tank in 3.33 min of spraying",
          legs[0]["time_s"] > 200 and "litres" not in legs[0])
    sp = s["sprayed"]
    check("1 litres = sprayed area x 25 L/ha", near(sp["standalone_ha"] * 25, sp["standalone_l"],
                                                    0.1) and near(sp["rtk_ha"] * 25,
                                                                  sp["rtk_l"], 0.1))
    d = s["day"]
    check("1 pack flight time = usable energy / mean power",
          near(568.3 * 60 / d["p_avg_w"], d["pack_flight_min"], 0.1))
    check("1 a day = fields per day x area sprayed inside the buffer",
          near(d["fields_per_day"] * sp["standalone_ha"], d["ha_per_day"], 0.1))
    check("1 acres = hectares / 0.4047", near(d["ha_per_day"] / 0.4047, d["acres_per_day"], 0.2))
    check("1 packs in rotation = chargers + 2", d["packs_in_rotation"] == d["chargers"] + 2)
    m = s["money"]["1000"]
    check("1 break-even = fixed / (fee - variable)",
          near(m["fixed_per_year"] / (m["fee"] - 60), m["breakeven_acres"], 1))
    for k, v in s["money"].items():
        check(f"1 cost per acre at {k} acres = fixed / acres + 60",
              near(v["fixed_per_year"] / int(k) + 60, v["cost_per_acre"], 1))


def mapping():
    m = j("mapping.json")
    p = m["plan"]
    check("2 GSD = 60 m / 1,200 px = 5 cm", near(60 / 1200 * 100, p["gsd_cm"], 0.01))
    check("2 footprint 720 x 960 px at 5 cm = 36 x 48 m", p["foot"] == [36.0, 48.0])
    check("2 80 % forward, 70 % side overlap: 7.2 m and 14.4 m",
          near(p["dx"], 7.2, 0.01) and near(p["dy"], 14.4, 0.01))
    check("2 photo interval 7.2 m / 6 m/s = 1.2 s", near(p["interval_s"], 1.2, 0.01))
    check("2 height error H^2/(f B) x 0.3 px = 0.125 m for neighbours",
          near(60 ** 2 / (1200 * 7.2) * 0.3, 0.125, 1e-3))
    mt = m["match"]
    check("2 more than 95 % of ratio-test matches pass the epipolar check",
          mt["inlier_ratio"] > 0.95, mt["inlier_ratio"])
    check("2 views per point = observations / points",
          near(mt["observations"] / mt["points"], mt["views_per_point"], 0.01))
    c = m["cases"]
    g = c["GNSS only"]
    check("2 GNSS only: the block moves by the receiver bias (1.2, -0.8, 2.4)",
          near(g["mean"][0], 1.2, 0.15) and near(g["mean"][1], -0.8, 0.15)
          and near(g["mean"][2], 2.4, 0.15), g["mean"])
    check("2 GNSS only: photos fit each other to under 0.2 px", g["reproj_rms"] < 0.2)
    check("2 the camera unknowns 176 x 6 = 1,056", 176 * 6 == 1056)
    g5 = c["GNSS + 5 GCPs"]
    check("2 five GCPs meet Survey of India's 10 cm (urban)",
          g5["rmse_h"] < 0.10 and g5["rmse_v"] < 0.10, (g5["rmse_h"], g5["rmse_v"]))
    g2 = c["GNSS + 2 GCPs on one edge"]
    check("2 two GCPs on one edge: heights tilt (vertical > 5 x five-GCP)",
          g2["rmse_v"] > 5 * g5["rmse_v"] and g2["rmse_h"] < 0.10)
    r = c["RTK, no GCPs"]
    check("2 RTK with a perfect camera: under 3 cm", r["rmse_h"] < 0.03 and r["rmse_v"] < 0.03)
    fo = c["RTK, focal length 0.5 % off"]
    check("2 RTK with the focal length 0.5 % off: heights off by about 0.5 % of 60 m",
          0.15 < abs(fo["mean"][2]) < 0.45 and fo["rmse_v"] > 10 * r["rmse_v"], fo["mean"])
    v = m["volume"]
    check("2 the cone's volume pi r^2 h / 3 = 424.1 m3", near(math.pi * 81 * 5 / 3, v["true"], 0.1))
    check("2 the mapped stockpile volume within 3 %", abs(v["error_pct"]) < 3, v["error_pct"])
    check("2 DSM on open ground within 15 cm on average", m["dsm"]["mae_ground"] < 0.15)
    check("2 DTM within 30 cm on average", m["dtm"]["mae"] < 0.30, m["dtm"])
    t = m["trees"]
    check("2 the map's CHM misses the dark tree crowns: heights over 4 m too low",
          t["mean_err"] < -4, t["mean_err"])
    import numpy as np                                    # the method on the true surface
    sys.path.insert(0, str(HERE))
    import village as V
    z = np.load(RES / "mapping.npz")
    chm = z["truth_dsm"][::-1] - z["dtm"][::-1]
    ny, nx = chm.shape
    X, Y = np.meshgrid((np.arange(nx) + 0.5) * 0.5, (np.arange(ny) + 0.5) * 0.5)
    err = [chm[(X - x0) ** 2 + (Y - y0) ** 2 < r * r].max() - h
           for x0, y0, r, h in V._trees(np.random.default_rng(39))]
    check("2 true DSM - mapped DTM gives every tree's height within 0.2 m",
          max(abs(e) for e in err) <= 0.2, round(max(abs(e) for e in err), 3))


def inspect():
    s = j("inspect.json")
    f = 2113.0                                           # ZT6 visible focal length, px
    for w, d in s["crack"].items():
        mm = float(w.split()[0])
        check(f"3 {w}: find at a quarter pixel, measure over two pixels",
              near(mm / 1000 / 0.25 * f, d["ZT6 visible"]["detect_m"], 0.02)
              and near(mm / 1000 / 2 * f, d["ZT6 visible"]["measure_m"], 0.02)
              and near(d["30x zoom"]["detect_m"] / d["ZT6 visible"]["detect_m"], 30, 0.3))
    t = s["tower"]
    check("3 tower: 70 % vertical overlap leaves 30 % of 15.3 m between rings",
          near(0.3 * t["h_cover"], t["ring_step"], 0.05))
    check("3 tower: photos = rings x photos per ring", t["photos"] == t["rings"] * t["per_ring"])
    check("3 tower: 8 degree steps give 45 photos per ring", t["per_ring"] == 360 // 8)
    check("3 tower: GSD = 15 m / f", near(15 / f * 1000, t["gsd_mm"], 0.1))
    so = s["standoff"]
    check("3 standoff = GNSS 95 % + 1.5 m drift + 0.67 m stop + 1 m",
          all(near(v[0], e + 1.5 + 0.67 + 1.0, 0.01) for v, e in
              zip(so.values(), (2.5, 1.5, 0.05))), list(so))
    check("3 stopping distance 1 m/s: 0.5 s reaction + v^2/(2 x 3)",
          near(1 * 0.5 + 1 / 6, 0.67, 0.01))
    so = s["solar"]
    check("3 solar: screening needs more flights than measuring",
          so["screening at 5 m/s"]["flights"] > so["measuring at 2 m/s"]["flights"])
    check("3 solar: smear at 2 m/s under 1 px", so["measuring at 2 m/s"]["smear_px"] < 1)


def delivery():
    d = j("delivery.json")
    check("4 thrust limit: 4 x 18.53 N / (1.8 g) = 4.199 kg",
          near(4 * 18.53 / (1.8 * 9.80665), d["m_max"], 0.002))
    c = d["cases"]
    for k, v in c.items():
        check(f"4 {k}: payload = 4.199 kg - empty mass",
              near(d["m_max"] - v["mass_empty"], v["payload_max"], 0.002))
    check("4 one pack: 86.6 A a cell is over P45B's 45 A, the case is refused",
          not c["1 packs"]["cell_ok"] and c["2 packs"]["cell_ok"])
    check("4 currents halve and third with two and three packs",
          near(c["1 packs"]["i_cell_full"] / 2, c["2 packs"]["i_cell_full"], 0.1)
          and near(c["1 packs"]["i_cell_full"] / 3, c["3 packs"]["i_cell_full"], 0.1))
    w = d["wind_radius_200g"]
    check("4 wind: radius follows 1 - (w/V)^2 within 1 km",
          all(near(w["0"] * (1 - (float(k) / 16) ** 2), v, 1.0) for k, v in w.items()))
    check("4 a winch saves the landing's VTOL energy: longer radius",
          d["winch_radius_200g"] > d["land_radius_200g"])
    tr = d["trips"]
    check("4 every PHC is faster by drone than by road",
          all(t["flight_min"] < t["road_min"] for t in tr))
    check("4 road time = 1.4 x km / 25 km/h", all(near(t["km"] * 1.4 / 25 * 60, t["road_min"],
                                                       0.1) for t in tr))
    fl = d["fleet"]
    check("4 two drones for 12 h of work in 10 h at 70 % utilisation",
          fl["drones"] == math.ceil(fl["hours_needed"] / (10 * 0.7)))
    check("4 i-Drone 15 km at 16 m/s = 15.6 min", near(15000 / 16 / 60, d["idrone"]["min_at_16"],
                                                       0.05))


def search():
    s = j("sar.json")
    check("5 thermal GSD 60 m x 12 um / 13 mm = 5.54 cm",
          near(60 * 12e-6 / 0.013 * 100, s["gsd_cm"], 0.01))
    check("5 a 0.5 m person covers 9 px", near(50 / s["gsd_cm"], s["person_px"], 0.1))
    check("5 sweep rate = W x V", near(s["sweep_width"] * s["speed"] * 3600 / 1e6,
                                       s["sweep_rate_km2_h"], 0.002))
    for r in s["spacing"]:
        check(f"5 S = {r['S']} m: C = W/S and POD random = 1 - e^-C",
              near(s["sweep_width"] / r["S"], r["C"], 0.002)
              and near(1 - math.exp(-r["C"]), r["pod_random"], 0.002)
              and r["pod_mc"] >= r["pod_random"] - 0.01)
    al, ev = s["allocate"], s["even"]
    for k in al:
        check(f"5 {k}: allocation by POA beats spreading evenly",
              al[k]["pos"] >= ev[k]["pos"] - 1e-3, f"{al[k]['pos']} vs {ev[k]['pos']}")
    check("5 POS stays under the canopy limit 0.7", all(v["pos"] < 0.7 for v in al.values()))
    check("5 POS = 0.7 visible x sum POA x POD (0.5 h)",
          near(0.7 * (0.6 * al["0.5 h"]["pod"][0] + 0.4 * al["0.5 h"]["pod"][1]),
               al["0.5 h"]["pos"], 0.002))


def sources():
    txt = "\n".join(p_.read_text() for p_ in sorted(SRC.glob("*.md")))
    for q in (
        "April 24, 2020",
        "drone flying\n    completed in 3,17,715 villages",
        "nearly 2.25 crore property cards",
        "Rs.132 lakh\n    crore",
        "UAV/Drone Images with 5 cm or better resolution",
        "+/- 10 CM or better for Urban areas",
        "PPK/RTK Enabled UAV require very less GCPs",
        "launched Kisan Drones at 100 places",
        "At least 10 times more area",
        "80-90 per cent of water",
        "Rs. 10 lakh,\n    whichever is less",
        "less than 100 m from target area",
        "twenty-four hours in advance",
        "minimize turn around",
        "Return to Home (RTH) on\n    empty tank",
        "Triple rinse of empty container is mandatory.",
        "Do not spray during active bee foraging period",
        "Only DGCA certified pilots",
        "Majority of land holdings are small",
        "conditional exemption",
        "Koopman",
        "Beating Retreat",
        "Central Financial Assistance @ 80% of the cost of drone",
        "up to a maximum of ₹ 8.0 lakhs",
        "Chautara",
    ):
        check(f"6 source notes contain: {q.split()[0]} ... {q.split()[-1]}", q in txt)


def main():
    for f in (spray, mapping, inspect, delivery, search, sources):
        f()
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
