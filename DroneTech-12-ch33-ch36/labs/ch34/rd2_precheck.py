"""RD-2's pre-flight mission check (R146, R213): the mission against the fences, before take-off.

ArduPilot's own pre-arm check (AC_Fence::pre_arm_check) asks only whether the drone is
breaching a fence *now*; it never looks at the mission. PX4 checks each waypoint
against its geofence (Lab 25.2). Neither checks the legs between waypoints against
exclusion zones, the corners, or where a straight return home would go. This tool
does, from a QGroundControl .plan file (the format of Chapter 28):

    1 fence circle   every position at least M_H inside the circle, where
                     M_H = v^2 / (2 a) + 2 m (braking from WP_SPD at WP_ACC, plus GNSS)
    2 ceiling        every altitude at least 5 m under the fence ceiling
    3 legs           every straight leg (home -> first waypoint -> ... -> last) at
                     least M_X outside every exclusion polygon or circle, and inside
                     every inclusion polygon (by M_X)
    4 return home    from every point of the route, a straight line home stays M_X
                     clear of exclusion zones; if not, the plain RTL failsafe crosses
                     them (Lab 34.3): a warning, with the fix (SmartRTL or OA_TYPE 2)
    5 energy         route time (each leg L / WP_SPD + WP_SPD / WP_ACC, stopping at
                     every waypoint), plus climb and landing, at the measured hover
                     current, must leave BATT_LOW_MAH plus 10 % of capacity unused
    6 ending         the mission ends with RTL or LAND
    7 splines        spline legs are checked as straight lines: a warning

    tools/sitl/venv/bin/python labs/ch34/rd2_precheck.py some.plan
Exit status 0 when every rule passes (warnings allowed), 1 otherwise.
"""
import json
import math
import sys
from pathlib import Path

from shapely import geometry as G

WAYPOINT, SPLINE, TAKEOFF, LAND, RTL = 16, 82, 22, 21, 20
RD2 = dict(fence_radius=470.0, fence_alt=115.0, wp_spd=10.0, wp_acc=2.5, gnss=2.0,
           margin_x=10.0, margin_v=5.0, capacity=8400.0, low_mah=1680.0,
           amps=15.0, climb=2.5, land_rate=1.0)        # Chapters 25, 31; R145, R146


def ne(lat, lon, home):
    r = 6378137.0
    return (math.radians(lat - home[0]) * r,
            math.radians(lon - home[1]) * r * math.cos(math.radians(home[0])))


def read_plan(plan):
    """Home, the route [(n, e, alt, command)], fences in metres from home."""
    if not isinstance(plan, dict):
        plan = json.loads(Path(plan).read_text())
    m = plan["mission"]
    home = m["plannedHomePosition"]
    route = []
    for it in m["items"]:
        cmd, p = it["command"], it["params"]
        if cmd in (WAYPOINT, SPLINE, TAKEOFF, LAND) and p[4] is not None:
            n, e = ne(p[4], p[5], home)
            if cmd == TAKEOFF and abs(n) < 1 and abs(e) < 1:
                n = e = 0.0
            route.append((n, e, float(p[6]), cmd))
        elif cmd == RTL:
            route.append((0.0, 0.0, None, RTL))
    gf = plan.get("geoFence", {})
    fences = dict(circles=[], polygons=[])
    for c in gf.get("circles", []):
        n, e = ne(*c["circle"]["center"], home)
        fences["circles"].append((c["inclusion"], (n, e), c["circle"]["radius"]))
    for pg in gf.get("polygons", []):
        fences["polygons"].append((pg["inclusion"], [ne(a, b, home) for a, b in pg["polygon"]]))
    return home, route, fences


def write_plan(path, home, route, fences=None):
    """A QGroundControl .plan from metres: route [(n, e, alt, command)]."""
    def ll(n, e):
        r = 6378137.0
        return [home[0] + math.degrees(n / r),
                home[1] + math.degrees(e / (r * math.cos(math.radians(home[0]))))]
    items = []
    for k, (n, e, alt, cmd) in enumerate(route):
        p = [0, 0, 0, None, None, None, None] if cmd == RTL else [0, 0, 0, None] + ll(n, e) + [alt]
        items.append(dict(type="SimpleItem", autoContinue=True, command=cmd, doJumpId=k + 1,
                          frame=2 if cmd == RTL else 3, params=p))
    f = fences or dict(circles=[], polygons=[])
    gf = dict(version=2,
              circles=[dict(inclusion=inc, version=1, circle=dict(center=ll(*c), radius=r))
                       for inc, c, r in f["circles"]],
              polygons=[dict(inclusion=inc, version=1, polygon=[ll(*q) for q in pts])
                        for inc, pts in f["polygons"]])
    plan = dict(fileType="Plan", version=1, groundStation="RD-2 lab (Chapter 34)",
                mission=dict(version=2, firmwareType=3, vehicleType=2, cruiseSpeed=10,
                             hoverSpeed=5, plannedHomePosition=list(home), items=items),
                geoFence=gf, rallyPoints=dict(version=2, points=[]))
    Path(path).write_text(json.dumps(plan, indent=1))
    return plan


def check(plan, limits=None, fence_from_params=True):
    L = dict(RD2, **(limits or {}))
    home, route, fences = read_plan(plan)
    if fence_from_params and not any(inc for inc, _, _ in fences["circles"]):
        fences["circles"].append((True, (0.0, 0.0), L["fence_radius"]))
    pts = [(0.0, 0.0)] + [(n, e) for n, e, a, c in route]
    rtl_leg = len(route) if route and route[-1][3] == RTL else None   # the last leg is RTL
    alts = [a for n, e, a, c in route if a is not None]
    out = []

    def rule(name, ok, detail, warn=False):
        out.append(dict(rule=name, result="PASS" if ok else ("WARN" if warn else "FAIL"),
                        detail=detail))

    m_h = L["wp_spd"] ** 2 / (2 * L["wp_acc"]) + L["gnss"]
    worst = []
    for inc, c, r in fences["circles"]:
        if inc:
            far = max(math.dist(p, c) for p in pts)
            worst.append((r - far, far, r))
    if worst:
        slack, far, r = min(worst)
        rule("1 fence circle", slack >= m_h,
             f"farthest point {far:.0f} m from the centre of a {r:.0f} m fence; "
             f"needs {m_h:.0f} m inside (braking {m_h - L['gnss']:.0f} m + GNSS)")
    hi = max(alts) if alts else 0.0
    rule("2 ceiling", hi <= L["fence_alt"] - L["margin_v"],
         f"highest {hi:.0f} m, ceiling {L['fence_alt']:.0f} m less {L['margin_v']:.0f} m")

    legs = [G.LineString([a, b]) for a, b in zip(pts[:-1], pts[1:]) if a != b]
    bad = []
    excl = []
    for inc, poly in fences["polygons"]:
        P = G.Polygon(poly)
        if inc:
            inner = P.buffer(-L["margin_x"])
            bad += [f"leg {i + 1} leaves the inclusion polygon" for i, g in enumerate(legs)
                    if not inner.contains(g)]
        else:
            excl.append(P)
    for inc, c, r in fences["circles"]:
        if not inc:
            excl.append(G.Point(c).buffer(r, quad_segs=16))
    for i, g in enumerate(legs):
        for P in excl:
            d = P.distance(g)
            if d < L["margin_x"] - 0.1:                  # 0.1 m: geometry rounding
                where = "crosses" if d == 0 else f"passes {d:.1f} m from"
                tag = " (the RTL home)" if i + 1 == rtl_leg else ""
                bad.append(f"leg {i + 1}{tag} {where} an exclusion zone")
    rule("3 legs", not bad, "; ".join(bad) if bad else
         f"{len(legs)} legs, all at least {L['margin_x']:.0f} m clear")

    cross = []
    for i, g in enumerate(legs):
        for d in range(0, int(g.length) + 1, 5):
            q = g.interpolate(d)
            home_line = G.LineString([(q.x, q.y), (0.0, 0.0)])
            if any(P.distance(home_line) < L["margin_x"] for P in excl):
                cross.append(i + 1)
                break
    rule("4 return home", not cross,
         f"a straight return home from legs {cross} crosses an exclusion zone: make "
         "the failsafes SmartRTL (BATT_FS_LOW_ACT 3, FS_THR_ENABLE 4, FS_GCS_ENABLE 3) "
         "or plan around fences (OA_TYPE 2)" if cross else
         "a straight return home from anywhere on the route is clear", warn=True)

    length = sum(g.length for g in legs)
    # each leg starts and ends at rest: speeding up and braking at WP_ACC cost v / a
    # seconds more than cruising the whole leg at WP_SPD (Worked example 34.6)
    t = (length / L["wp_spd"] + (hi / L["climb"] if alts else 0) + hi / L["land_rate"]
         + len(legs) * L["wp_spd"] / L["wp_acc"])
    need = t * L["amps"] / 3.6
    spare = L["capacity"] - L["low_mah"] - need
    rule("5 energy", spare >= 0.1 * L["capacity"],
         f"route {length:.0f} m, about {t / 60:.1f} min, {need:.0f} mAh; "
         f"{spare:.0f} mAh spare above BATT_LOW_MAH")
    last = route[-1][3] if route else None
    rule("6 ending", last in (RTL, LAND), "ends with RTL" if last == RTL else
         ("ends with LAND" if last == LAND else "ends hovering at the last waypoint"))
    spl = [i for i, r in enumerate(route) if r[3] == SPLINE]
    rule("7 splines", not spl, f"{len(spl)} spline legs checked as straight lines"
         if spl else "no spline legs", warn=True)
    return out


def verdict(results):
    return "FAIL" if any(r["result"] == "FAIL" for r in results) else "PASS"


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: rd2_precheck.py MISSION.plan    (a QGroundControl plan; examples "
                 "in labs/ch34/results/plans/)")
    res = check(sys.argv[1])
    for r in res:
        print(f"{r['result']:5} {r['rule']:15} {r['detail']}")
    print(verdict(res))
    sys.exit(0 if verdict(res) == "PASS" else 1)
