"""Lab 42.2: green, yellow and red zones around an airport, and five survey jobs.

The zone rules are distances from the airport's *perimeter*, not from a point:
  green  up to 120 m, where not red or yellow                       (rule 3)
  green  up to 60 m in the band 8 to 12 km from the perimeter       (rule 3)
  yellow above those heights, and from the ground in the 5-8 km band (rule 3; PIB 24 Sep 2021)
  inside 5 km the airspace map decides (red or yellow); this lab treats it as "ask"
  red    notified areas; temporary red zones up to 96 h at a time   (rule 24)
A distance from a polygon's edge makes bands shaped like a running track, not circles.

The airport here is synthetic (a 4.4 km runway strip with an apron) and so are the red
zone, the temporary red zone and the five job areas: the real map is on Digital Sky and
must be read before every flight (rule 21). Part 2 asks why a check 7 days ahead and a
check on the day are both needed (rules 23 and 24). Part 3 estimates how much of India
the old 45 km and the new 12 km yellow rings would cover.

    tools/sitl/venv/bin/python labs/ch42/zones.py

Writes results/zones.json (with the polygons, for the figure).
"""
import json
import math
from pathlib import Path

from shapely.geometry import Point, Polygon, box, mapping
from shapely import affinity

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# --------------------------------------------------------------- geometry (km, ENU)
runway = affinity.rotate(box(-2.2, -0.35, 2.2, 0.35), 9, origin=(0, 0))   # 09/27 strip
apron = box(-0.9, 0.3, 0.9, 1.2)
AIRPORT = runway.union(apron).convex_hull          # the aerodrome perimeter (synthetic)
RED = Point(-13.0, 10.0).buffer(2.0)               # a notified installation (synthetic)
TEMP_RED = Point(14.0, -9.0).buffer(1.5)           # a VIP visit, 96 h (synthetic)
TEMP_FROM, TEMP_HOURS = 70.0, 96.0                 # hours after planning time t = 0
JOB_M = 0.30                                       # job squares 300 m across


def job(name, x, y, h_m):
    return dict(name=name, poly=box(x - JOB_M / 2, y - JOB_M / 2, x + JOB_M / 2,
                                    y + JOB_M / 2), height_m=h_m)


JOBS = [job("A solar plant", 9.7, 4.0, 25),         # R204: thermal survey at 25 m
        job("B brick kiln", 0.5, -6.8, 25),
        job("C farm map", -16.5, -6.0, 90),
        job("D water tank", -13.0, 7.7, 40),
        job("E school roof", 13.3, -10.2, 25)]


def ceiling_at(p, t_h=None):
    """Highest height (m) that needs no permission at point p, and the reason."""
    if RED.contains(p):
        return 0, "red (notified)"
    if t_h is not None and TEMP_FROM <= t_h < TEMP_FROM + TEMP_HOURS \
            and TEMP_RED.contains(p):
        return 0, "temporary red"
    d = AIRPORT.exterior.distance(p) if not AIRPORT.contains(p) else 0.0
    if d < 5:
        return 0, "within 5 km: map decides"
    if d < 8:
        return 0, "yellow from the ground (5-8 km)"
    if d < 12:
        return 60, "green to 60 m (8-12 km)"
    return 120, "green to 120 m"


def sample(poly, n=9):
    x0, y0, x1, y1 = poly.bounds
    return [Point(x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * j / (n - 1))
            for i in range(n) for j in range(n)]


def assess(j, t_h=None):
    pts = sample(j["poly"])
    res = [ceiling_at(p, t_h) for p in pts]
    ceil = min(r[0] for r in res)
    reasons = sorted({r[1] for r in res})
    d_air = AIRPORT.exterior.distance(j["poly"])
    edges = [abs(d_air - b) for b in (5, 8, 12)]
    d_red = RED.exterior.distance(j["poly"]) if not RED.intersects(j["poly"]) else 0.0
    return dict(ceiling_m=ceil, needs_permission=j["height_m"] > ceil, reasons=reasons,
                dist_perimeter_km=round(d_air, 3),
                nearest_band_edge_m=round(1000 * min(edges), 1),
                dist_red_m=round(1000 * d_red, 1))


# ---------------------------------------------- Part 2: when must the map be read?
def check_days(update_day, notice_days=7):
    """Rule 23: a zone change made on day u takes effect no sooner than u + 7. A check
    on day T - 7 sees every change that can be in force on day T (if the platform shows
    changes on the day they are made). Rule 24's temporary red zones need no notice:
    only a check on the day can see them."""
    return update_day + notice_days


def part2(flight_day=0):
    rows = []
    for u in range(-12, 1):
        eff = check_days(u)
        rows.append(dict(update_day=u, effective_from=eff,
                         in_force_on_flight=eff <= flight_day,
                         seen_by_check_at_T_minus_7=u <= -7))
    missed = [r for r in rows if r["in_force_on_flight"]
              and not r["seen_by_check_at_T_minus_7"]]
    return dict(rows=rows, missed_by_T_minus_7=len(missed))


# ------------------------------------------- Part 3: 45 km against 12 km, all India
INDIA_KM2 = 3_287_263          # area of India
AIRPORTS = 166                 # operational airports, Oct 2026 (PIB factsheet, BVN 2026)


def part3():
    out = {}
    for r in (12, 45):
        ring = AIRPORT.buffer(r, quad_segs=64)
        out[f"{r} km"] = dict(one_airport_km2=round(ring.area, 1),
                              all_airports_km2=round(AIRPORTS * ring.area),
                              share_of_india=round(AIRPORTS * ring.area / INDIA_KM2, 4))
    circle12 = math.pi * 12 ** 2
    out["circle_12_km2"] = round(circle12, 1)
    return out


def coords(g):
    """Polygon(s) as lists of [x, y] rings for the figure (exteriors only)."""
    geoms = getattr(g, "geoms", [g])
    return [[[round(x, 4), round(y, 4)] for x, y in p.exterior.coords] for p in geoms]


def main():
    RES.mkdir(exist_ok=True)
    rows = []
    for j in JOBS:
        plan = assess(j)                     # at planning, 7 days ahead (t = 0)
        day = assess(j, t_h=TEMP_FROM + 24)  # on the flight day, inside the 96 h
        rows.append(dict(job=j["name"], height_m=j["height_m"], plan=plan, day=day))
        print(f"{j['name']:<14} {plan['dist_perimeter_km']:>6.2f} km  ceiling "
              f"{plan['ceiling_m']:>3} m -> {day['ceiling_m']:>3} m on the day  "
              f"fly {j['height_m']} m: "
              f"{'PERMISSION' if day['needs_permission'] else 'no permission'}  "
              f"{'; '.join(day['reasons'])}  (band edge {plan['nearest_band_edge_m']} m)")
    p2 = part2()
    print(f"Part 2: zone changes in force on the day but made after T-7: "
          f"{p2['missed_by_T_minus_7']} (rule 23); temporary red zones: only "
          f"the check on the day sees them (rule 24)")
    p3 = part3()
    for k in ("12 km", "45 km"):
        v = p3[k]
        print(f"Part 3: yellow ring {k}: {v['one_airport_km2']:,} km2 per airport, "
              f"{v['all_airports_km2']:,} km2 for {AIRPORTS} airports "
              f"= {100 * v['share_of_india']:.1f} % of India (no overlaps removed)")
    bands = {f"{r}": coords(AIRPORT.buffer(r, quad_segs=64)) for r in (5, 8, 12)}
    json.dump(dict(jobs=rows, part2=p2, part3=p3,
                   geometry=dict(airport=coords(AIRPORT), bands=bands, red=coords(RED),
                                 temp_red=coords(TEMP_RED),
                                 temp_notice=coords(TEMP_RED.buffer(5, quad_segs=64)),
                                 jobs={j["name"]: coords(j["poly"]) for j in JOBS}),
                   temp_from_h=TEMP_FROM, temp_hours=TEMP_HOURS),
              open(RES / "zones.json", "w"), indent=1)
    print("wrote results/zones.json")


if __name__ == "__main__":
    main()
