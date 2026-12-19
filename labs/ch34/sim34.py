"""Chapter 34's link to ArduCopter 4.7.3 SITL: Chapter 31's helper, a run folder of
our own, missions (plain or spline waypoints), fences and trajectory streaming.

Nothing here changes the earlier chapters' files: sitl31.SITL is imported and its
run folder is pointed at tools/sitl/run-ch34. Every simulator still runs under
`nice -n 15` in its own process group, and only that group is stopped.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch31"))
sys.path.insert(0, str(ROOT / "labs" / "ch31" / "model"))
import sitl31 as S                                  # noqa: E402  Chapter 31's helper
from rd2_frame import frame_json                    # noqa: E402  corrected frame (Lab 31.1)

S.RUN = ROOT / "tools" / "sitl" / "run-ch34"
MAV = S.MAV
gcs = S.gcs
HOME = S.HOME
# SET_POSITION_TARGET_LOCAL_NED: position, velocity and acceleration used; yaw ignored
PVA = (1 << 10) | (1 << 11)


def rd2(name, params=None, speedup=5, instance=0, home=HOME):
    """RD-2 with Chapter 25's parameters and Chapter 31's corrected frame."""
    return S.SITL(name, frame_json(corrected=True), params=params, speedup=speedup,
                  instance=instance, home=home)


def latlon(n, e, home=HOME):
    lat = home[0] + math.degrees(n / 6378137.0)
    lon = home[1] + math.degrees(e / (6378137.0 * math.cos(math.radians(home[0]))))
    return lat, lon


def mission(link, wps, alt0=30.0, spline=False, home=HOME, rtl=True):
    """MISSION_ITEM_INT list: home, take-off to alt0, waypoints (n, e, alt), RTL."""
    def item(seq, cmd, n=0.0, e=0.0, alt=0.0, frame=MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT):
        lat, lon = latlon(n, e, home)
        return link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, seq, frame, cmd, 0, 1, 0, 0, 0, 0,
            int(lat * 1e7), int(lon * 1e7), alt, MAV.MAV_MISSION_TYPE_MISSION)
    wp = MAV.MAV_CMD_NAV_SPLINE_WAYPOINT if spline else MAV.MAV_CMD_NAV_WAYPOINT
    out = [item(0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
           item(1, MAV.MAV_CMD_NAV_TAKEOFF, alt=alt0)]
    for n, e, alt in wps:
        out.append(item(len(out), wp, n, e, alt))
    if rtl:
        out.append(item(len(out), MAV.MAV_CMD_NAV_RETURN_TO_LAUNCH))
    return out


def fence_items(link, polygons=(), circles=(), home=HOME):
    """Fence items: polygons as (kind, [(n, e), ...]) with kind 'in' or 'out', and
    circles as (kind, (n, e), radius)."""
    out = []
    for kind, pts in polygons:
        cmd = (MAV.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION if kind == "in"
               else MAV.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)
        for n, e in pts:
            lat, lon = latlon(n, e, home)
            out.append(link.mav.mission_item_int_encode(
                link.tsys, link.tcomp, len(out), MAV.MAV_FRAME_GLOBAL, cmd, 0, 1,
                len(pts), 0, 0, 0, int(lat * 1e7), int(lon * 1e7), 0,
                MAV.MAV_MISSION_TYPE_FENCE))
    for kind, (n, e), r in circles:
        cmd = (MAV.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION if kind == "in"
               else MAV.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)
        lat, lon = latlon(n, e, home)
        out.append(link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, len(out), MAV.MAV_FRAME_GLOBAL, cmd, 0, 1,
            r, 0, 0, 0, int(lat * 1e7), int(lon * 1e7), 0, MAV.MAV_MISSION_TYPE_FENCE))
    return out


def send_pva(s, p, v, a):
    """One position + velocity + acceleration target (north, east, up -> NED)."""
    s.link.mav.set_position_target_local_ned_send(
        0, 1, 1, MAV.MAV_FRAME_LOCAL_NED, PVA, p[0], p[1], -p[2], v[0], v[1], -v[2],
        a[0], a[1], -a[2], 0, 0)


def leave_and_arrive(T, start, end, leave_m=1.0, arrive_m=2.0, t_from=None):
    """Times (true position) when the drone first leaves `start` by leave_m and
    first comes within arrive_m of `end` afterwards (horizontal)."""
    t, n, e = T["t"], T["n"], T["e"]
    ok = np.ones_like(t, bool) if t_from is None else t >= t_from
    d0 = np.hypot(n - start[0], e - start[1])
    i0 = np.nonzero(ok & (d0 > leave_m))[0]
    if len(i0) == 0:
        return None, None
    i0 = i0[0]
    d1 = np.hypot(n - end[0], e - end[1])
    i1 = np.nonzero((np.arange(len(t)) > i0) & (d1 < arrive_m))[0]
    return float(t[i0]), (float(t[i1[0]]) if len(i1) else None)
