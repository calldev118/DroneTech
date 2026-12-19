"""Chapter 35's link to ArduCopter 4.7.3 SITL: Chapter 34's helper (itself Chapter 31's),
with a run folder of our own, missions that carry DO commands (camera trigger distance,
sprayer, region of interest), and a record of the camera's feedback messages and of
servo outputs 9 to 16.

Nothing in the earlier chapters' files changes. Every simulator still runs under
`nice -n 15` in its own process group, and only that group is stopped.
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch34"))
import sim34 as X                                   # noqa: E402  Chapter 34's helper

S = X.S
S.RUN = ROOT / "tools" / "sitl" / "run-ch35"
MAV = X.MAV
gcs = X.gcs
HOME = X.HOME
latlon = X.latlon
ned = S.ned


class RD2(S.SITL):
    """RD-2 in SITL that also keeps CAMERA_FEEDBACK messages and servo outputs 9-16."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.photos = []            # (sim time, n, e, alt above home, roll, pitch, yaw, index)
        self.aux = []               # (sim time, n, e, ground speed, servo9 ... servo12)

    def _take(self, m):
        k = m.get_type()
        if k == "CAMERA_FEEDBACK":
            n, e = ned(m.lat * 1e-7, m.lng * 1e-7, self.home)
            self.photos.append((self.s["t"], n, e, m.alt_rel, m.roll, m.pitch, m.yaw,
                                m.img_idx))
        elif k == "SERVO_OUTPUT_RAW":
            self.aux.append((self.s["t"], self.s["n"], self.s["e"],
                             math.hypot(self.s["vn"], self.s["ve"]),
                             m.servo9_raw, m.servo10_raw, m.servo11_raw, m.servo12_raw))
        super()._take(m)


def rd2(name, params=None, speedup=5, instance=0, home=HOME):
    """RD-2 with Chapter 25's parameters and Chapter 31's corrected frame."""
    return RD2(name, X.frame_json(corrected=True), params=params, speedup=speedup,
               instance=instance, home=home)


def mission(link, steps, alt0=25.0, home=HOME, rtl=True):
    """MISSION_ITEM_INT list from steps: ("wp", n, e, alt), ("trigg", metres),
    ("spray", on), ("roi", n, e, alt), ("speed", m/s)."""
    def item(seq, cmd, p=(0, 0, 0, 0), n=0.0, e=0.0, alt=0.0, xy=True,
             frame=MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT):
        lat, lon = latlon(n, e, home) if xy else (0.0, 0.0)
        return link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, seq, frame, cmd, 0, 1, *p,
            int(lat * 1e7), int(lon * 1e7), alt, MAV.MAV_MISSION_TYPE_MISSION)
    out = [item(0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
           item(1, MAV.MAV_CMD_NAV_TAKEOFF, alt=alt0)]
    for st in steps:
        k = len(out)
        if st[0] == "wp":
            out.append(item(k, MAV.MAV_CMD_NAV_WAYPOINT, n=st[1], e=st[2], alt=st[3]))
        elif st[0] == "trigg":
            out.append(item(k, MAV.MAV_CMD_DO_SET_CAM_TRIGG_DIST, (st[1], 0, 1, 0), xy=False))
        elif st[0] == "spray":
            out.append(item(k, MAV.MAV_CMD_DO_SPRAYER, (1 if st[1] else 0, 0, 0, 0), xy=False))
        elif st[0] == "roi":
            out.append(item(k, MAV.MAV_CMD_DO_SET_ROI_LOCATION, n=st[1], e=st[2], alt=st[3]))
        elif st[0] == "speed":
            out.append(item(k, MAV.MAV_CMD_DO_CHANGE_SPEED, (1, st[1], -1, 0), xy=False))
        else:
            raise ValueError(st)
    if rtl:
        out.append(item(len(out), MAV.MAV_CMD_NAV_RETURN_TO_LAUNCH))
    return out


def fly_mission(s, items, end_ne, sim_timeout=1500, tol=1.5):
    """Upload, arm in GUIDED, start AUTO, run until RD-2 is within tol of end_ne."""
    up = gcs.upload(s.link, items)
    s.mode("GUIDED")
    s.arm()
    s.mode("AUTO")
    s.command(MAV.MAV_CMD_MISSION_START, 0, 0)
    t0 = s.s["t"]
    ok = s.run_until(lambda st: st["t"] - t0 > 20 and
                     math.hypot(st["n"] - end_ne[0], st["e"] - end_ne[1]) < tol, sim_timeout)
    return bool(up["ok"]), ok
