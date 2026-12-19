"""Lab 34.3: a behaviour tree flies RD-2's inspection, and the autopilot keeps the last word.

RD-2 (ArduCopter 4.7.3 SITL, 5x real speed) inspects four points 30 m up: P1 to the
north, P2 by the gate near home, P3 and P4 beyond a school the client asked us to keep
away from (an exclusion zone, kept 10 m clear). The companion computer runs this tree, ticked 5
times a simulated second:

    RD-2 inspection                         Sequence, reactive
    |-- autopilot lets us fly?              Condition: mode is still GUIDED
    `-- job or return                       Fallback, reactive
        |-- return early                    Sequence
        |   |-- energy short?               Condition: need > have (latched)
        |   |-- return home (planned)       Action
        |   `-- land                        Action
        `-- job                             Sequence with memory
            |-- take off 30 m
            |-- go to P1, capture P1, ... go to P4, capture P4
            |-- return home (planned)
            `-- land

"Go to" plans around every known zone with a visibility graph (as Lab 34.1) and
replans when the blackboard's zones change. Six flights:

    nominal          no fault
    fc_rtl           battery fault after P2, no energy check in the tree: the
                     autopilot's own failsafe (BATT_FS_LOW_ACT = 2, RTL) brings it home
    fc_smartrtl      the same, with BATT_FS_LOW_ACT = 3 (SmartRTL or RTL)
    bt_energy        the same fault, with the tree's energy check
    replan           a crane reported across the P1-P2 leg while RD-2 flies it
    bt_energy_noresend   bt_energy with the first run's bug: "go to" sends its target
                     once, and the halted job's "hold here" can arrive after it

The battery fault: after P2's capture the remaining-capacity estimate drops at once
to 230 mAh above the autopilot's low-battery line, BATT_LOW_MAH (1,680 mAh, 20 % of
RD-2's 8,400 mAh), as when a pack turns out not to have been fully charged: the
autopilot's BATT_CAPACITY is set to what was used plus 1,680 + 230.

    tools/sitl/venv/bin/python labs/ch34/bt_lab.py              # about 8 minutes
    tools/sitl/venv/bin/python labs/ch34/bt_lab.py replan       # one flight
Writes results/bt.json and results/bt.npz (Figure 34.4).
"""
import heapq
import json
import math
import sys
from pathlib import Path

import numpy as np
from shapely import geometry as G
from shapely import prepared

import bt as B
import sim34 as X

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
ALT = 30.0
HOMEP = (0.0, 0.0)
POINTS = {"P1": (180.0, 0.0), "P2": (30.0, 30.0), "P3": (60.0, 280.0),
          "P4": (170.0, 320.0)}                       # north, east (m)
SCHOOL = [(20, 120), (100, 120), (100, 200), (20, 200)]
CRANE = [(90, -10), (130, -10), (130, 30), (90, 30)]
R_ZONE = 10.0                                         # keep zones 10 m clear
CAPTURE_S = 5.0
ABOVE_LOW = 230.0                                     # mAh left above BATT_LOW_MAH
MARGIN = 150.0                                        # mAh above the autopilot's limit
CRUISE = 8.0                                          # m/s, mean over a leg (planning)
RESEND = True                                         # False repeats the first run's bug


# ----------------------------------------------------------------- planning
def vis_path(a, b, zones, r=R_ZONE):
    """Shortest path a -> b keeping r clear of the zone polygons (visibility graph)."""
    if not zones:
        return [tuple(a), tuple(b)]
    u = G.MultiPolygon([G.Polygon(z) for z in zones]).buffer(0)
    block = prepared.prep(u.buffer(r, quad_segs=2))
    if not block.intersects(G.LineString([a, b])):
        return [tuple(a), tuple(b)]
    corners = u.buffer(r + 2.0, quad_segs=4)       # corners a little wider than r, so
                                                    # legs between them stay r clear
    polys = list(corners.geoms) if hasattr(corners, "geoms") else [corners]
    nodes = [tuple(a), tuple(b)] + [c for p in polys for c in list(p.exterior.coords)[:-1]]
    n = len(nodes)
    dist, par = [math.inf] * n, [-1] * n
    dist[0] = 0.0
    q = [(0.0, 0)]
    while q:
        d, i = heapq.heappop(q)
        if d > dist[i]:
            continue
        if i == 1:
            break
        for j in range(n):
            if j != i and not block.intersects(G.LineString([nodes[i], nodes[j]])):
                w = d + math.dist(nodes[i], nodes[j])
                if w < dist[j]:
                    dist[j], par[j] = w, i
                    heapq.heappush(q, (w, j))
    path, i = [], 1
    while i != -1:
        path.append(nodes[i])
        i = par[i]
    return path[::-1]


def plen(path):
    return sum(math.dist(p, q) for p, q in zip(path[:-1], path[1:]))


# ----------------------------------------------------------------- actions
class TakeOff(B.Action):
    def __init__(self, s):
        super().__init__("take off 30 m")
        self.s = s

    def start(self, bb):
        self.s.mode("GUIDED")
        self.s.arm()
        self.s.command(X.MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, ALT)

    def poll(self, bb):
        return B.SUCCESS if -self.s.s["ed"] > ALT - 0.5 else B.RUNNING


class GoTo(B.Action):
    def __init__(self, s, name, target):
        super().__init__(name)
        self.s, self.target = s, target

    def plan(self, bb):
        here = (self.s.s["en"], self.s.s["ee"])
        self.path = vis_path(here, self.target, bb["zones"])
        self.k, self.version = 1, bb["zones_version"]
        bb["plans"].append((bb["t"], self.name, [list(p) for p in self.path]))
        self.s.goto(*self.path[1], ALT)
        self.sent = bb["t"]

    def start(self, bb):
        self.plan(bb)

    def poll(self, bb):
        if bb["zones_version"] != self.version:
            bb["events"].append((bb["t"], f"{self.name}: zones changed, replanned"))
            self.plan(bb)
        p = (self.s.s["en"], self.s.s["ee"])
        if math.dist(p, self.path[self.k]) < 2.0:
            if self.k == len(self.path) - 1:
                return B.SUCCESS
            self.k += 1
            self.s.goto(*self.path[self.k], ALT)
            self.sent = bb["t"]
        elif RESEND and bb["t"] - self.sent >= 1.0:
            # say it again every second: a halted action's last "hold here" may have
            # arrived after our "go" (Lab 34.3's first run hovered at P2 for a minute)
            self.s.goto(*self.path[self.k], ALT)
            self.sent = bb["t"]
        return B.RUNNING

    def stop(self, bb):
        self.s.goto(self.s.s["en"], self.s.s["ee"], ALT)        # hold here


class Capture(B.Action):
    def __init__(self, s, name):
        super().__init__(f"capture {name}")
        self.s, self.p = s, name

    def start(self, bb):
        self.t0 = bb["t"]

    def poll(self, bb):
        if bb["t"] - self.t0 >= CAPTURE_S:
            bb["captured"].append(self.p)
            return B.SUCCESS
        return B.RUNNING


class Land(B.Action):
    def __init__(self, s):
        super().__init__("land")
        self.s = s

    def start(self, bb):
        bb["we_land"] = True
        self.s.mode("LAND")

    def poll(self, bb):
        return B.SUCCESS if not self.s.s["armed"] else B.RUNNING


# ----------------------------------------------------------------- the tree
def build(s, bb, energy_check=True):
    job = [TakeOff(s)]
    for name, p in POINTS.items():
        job += [GoTo(s, f"go to {name}", p), Capture(s, name)]
    job += [GoTo(s, "return home", HOMEP), Land(s)]

    def fc_ok(bb):
        if not bb["armed_once"] or bb["we_land"]:
            return True
        return bb["mode"] == X.S.MODE_ID["GUIDED"]

    def short(bb):
        if bb["short"]:
            return True
        if not energy_check or not bb["armed_once"] or bb["t"] - bb["t_need"] < 1.0:
            return False
        bb["t_need"] = bb["t"]
        left = [n for n in POINTS if n not in bb["captured"]]
        pts = [(s.s["en"], s.s["ee"])] + [POINTS[n] for n in left] + [HOMEP]
        dist = sum(plen(vis_path(a, b, bb["zones"])) for a, b in zip(pts[:-1], pts[1:]))
        t_left = dist / CRUISE + CAPTURE_S * len(left) + ALT / 1.0 + 10.0
        amps = np.mean(bb["amps"][-150:]) if bb["amps"] else 15.0
        need = t_left * amps / 3.6 + bb["low_mah"] + MARGIN
        have = bb["capacity"] - s.s["mah"]
        bb["need_log"].append((round(bb["t"], 1), round(need), round(have)))
        if have < need:
            bb["short"] = True
            bb["events"].append((bb["t"], f"energy short: need {need:.0f}, have {have:.0f}"))
        return bb["short"]

    root = B.Sequence("RD-2 inspection", [
        B.Condition("autopilot lets us fly?", fc_ok),
        B.Fallback("job or return", [
            B.Sequence("return early", [B.Condition("energy short?", short),
                                        GoTo(s, "return home early", HOMEP), Land(s)]),
            B.Sequence("job", job, memory=True)]),
    ], memory=False)
    return root


def fly(case):
    p = dict(WP_ACC=2.5)
    if case == "fc_smartrtl":
        p["BATT_FS_LOW_ACT"] = 3
    with X.rd2(f"bt-{case}", params=p) as s:
        s.ready()
        cap = float(s.set_param("BATT_CAPACITY", s.params["BATT_CAPACITY"]))
        low = float(s.params["BATT_LOW_MAH"])
        bb = dict(t=s.s["t"], zones=[SCHOOL], zones_version=0, plans=[], events=[],
                  captured=[], short=False, t_need=0.0, need_log=[], amps=[],
                  capacity=cap, low_mah=low, mode=-1, armed_once=False, we_land=False)
        log = []
        root = build(s, bb, energy_check=case in ("nominal", "bt_energy", "replan",
                                                   "bt_energy_noresend"))
        root.attach(log)
        st = dict(last=-1.0, done=None, fault=False, crane=False, t_p1=None)

        def tick(t):
            if t - st["last"] < 0.2:
                return
            st["last"] = t
            bb.update(t=t, mode=s.s["mode"])
            if s.s["armed"]:
                bb["armed_once"] = True
                bb["amps"].append(s.s["amp"])
            if "P1" in bb["captured"] and st["t_p1"] is None:
                st["t_p1"] = t
            if (case in ("fc_rtl", "fc_smartrtl", "bt_energy", "bt_energy_noresend")
                    and "P2" in bb["captured"]
                    and not st["fault"]):
                st["fault"] = True
                left = bb["low_mah"] + ABOVE_LOW
                bb["capacity"] = s.s["mah"] + left
                s.set_param("BATT_CAPACITY", bb["capacity"], check=False)
                bb["events"].append((t, f"fault: capacity estimate now {bb['capacity']:.0f}"
                                        f" mAh, {left:.0f} left"))
            if case == "replan" and st["t_p1"] and t - st["t_p1"] > 3.0 and not st["crane"]:
                st["crane"] = True
                bb["zones"] = [SCHOOL, CRANE]
                bb["zones_version"] += 1
                bb["events"].append((t, "crane reported across the P1-P2 leg"))
            if st["done"] is None:
                r = root.tick(bb)
                if r != B.RUNNING:
                    st["done"] = (round(t, 1), r)
                    if r == B.FAILURE:
                        bb["events"].append((t, "tree yields: the autopilot has taken over"))
                        root.halt(bb)
        s.run_until(lambda x: bb["armed_once"] and not x["armed"] and x["t"] > 40, 900,
                    step=tick)
        s.run_for(2.0, step=tick)
        T = s.table()
        fly_ = T["armed"] > 0
        P = np.c_[T["n"], T["e"]][fly_]
        zone = prepared.prep(G.Polygon(SCHOOL))
        inside = [zone.contains(G.Point(*q)) for q in P]
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        in_zone_m = float(np.sum(seg[np.array(inside[1:]) | np.array(inside[:-1])]))
        near = float(np.min([G.Polygon(SCHOOL).exterior.distance(G.Point(*q))
                             if not z else 0.0 for q, z in zip(P, inside)]))
        modes = []
        names = {**X.S.MODES, 21: "SMART_RTL"}
        for m in T["mode"][fly_]:
            name = names.get(int(m), str(int(m)))
            if not modes or modes[-1] != name:
                modes.append(name)
        res = dict(case=case, tree=st["done"], captured=bb["captured"],
                   events=[(round(t, 1), e) for t, e in bb["events"]],
                   modes=modes, metres_in_school=round(in_zone_m, 1),
                   closest_to_school_m=round(near, 1),
                   landed_from_home_m=round(float(np.hypot(*P[-1])), 1),
                   left_at_landing_mah=round(bb["capacity"] - float(T["mah"][-1])),
                   flight_s=round(float(T["t"][fly_][-1] - T["t"][fly_][0]), 1),
                   autopilot_texts=[x for _, x in s.texts if "attery" in x or "ailsafe" in x],
                   plans=[(round(t, 1), n, [[round(a, 1) for a in q] for q in pth])
                          for t, n, pth in bb["plans"]],
                   trace=log, need_log=bb["need_log"][::5])
        if case == "replan":                      # only after the crane was reported
            crane = G.Polygon(CRANE)
            t_rep = [t for t, e in bb["events"] if e.startswith("crane")][0]
            after = T["t"][fly_] >= t_rep
            res["closest_to_crane_m"] = round(float(min(crane.distance(G.Point(*q))
                                                        for q in P[after])), 1)
            res["crane_reported_at_from_crane_m"] = round(float(crane.distance(
                G.Point(*P[after][0]))), 1)
        return res, P


def main():
    global RESEND
    cases = sys.argv[1:] or ["nominal", "fc_rtl", "fc_smartrtl", "bt_energy", "replan",
                             "bt_energy_noresend"]
    if "bt_energy_noresend" in cases:          # the bug, kept as a lesson: run it last
        cases = [c for c in cases if c != "bt_energy_noresend"] + ["bt_energy_noresend"]
    path = OUT / "bt.json"
    allres = json.loads(path.read_text()) if path.exists() else {}
    npz = dict(np.load(OUT / "bt.npz")) if (OUT / "bt.npz").exists() else {}
    for c in cases:
        RESEND = c != "bt_energy_noresend"
        r, P = fly(c)
        allres[c] = r
        npz[c] = P
        print({k: v for k, v in r.items() if k not in ("trace", "plans", "need_log")},
              flush=True)
    allres["world"] = dict(points=POINTS, school=SCHOOL, crane=CRANE, r_zone=R_ZONE,
                           above_low_mah=ABOVE_LOW, margin_mah=MARGIN)
    path.write_text(json.dumps(allres, indent=1))
    np.savez_compressed(OUT / "bt.npz", **npz)


if __name__ == "__main__":
    main()
