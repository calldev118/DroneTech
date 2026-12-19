"""RD-3 in ArduPlane 4.7.3 SITL for the Chapter 36 labs: start, fly, record.

Chapter 31's helper (labs/ch31/sitl31.py) flies ArduCopter; this one starts ArduPlane
with SITL's own plane model (SIM_Plane.cpp) and the coefficients that Lab 36.2 worked out
for RD-3 (results/rd3_sitl.json). Chapter 28's MAVLink link, Chapter 31's reading loop
and its stop-only-our-own-process-group rule are reused unchanged.

The model's limits, read in its source: its mass is fixed at 2 kg and its thrust (28 N
at full throttle) does not fall with airspeed. Lab 36.2 shrank the wing to keep RD-3's
wing loading and scaled every moment so that the angular accelerations are RD-3's;
here THR_MAX is set so that full throttle gives RD-3's thrust-to-weight ratio at 16 m/s
(10.3 N for 3.19 kg). Launches use SITL's launcher, which pushes the aircraft along the
ground while servo output 7 is above 1,700 us: -catapult gives 15 m/s^2 for at most 2 s,
-bungee 7 m/s^2 for 4 s, -throw 25 m/s^2 for 0.4 s. The labs use the catapult and let go
at 22 m/s (see tecs_lab.py). Lab 36.6 models RD-3's real launches.
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch31"))
import sitl31 as S                                  # noqa: E402  Chapter 31's helper
import rd3                                          # noqa: E402

MAV, gcs = S.MAV, S.gcs
AP_DIR = S.AP_DIR
AP_BIN = AP_DIR / "build" / "sitl" / "bin" / "arduplane"
RUN = ROOT / "tools" / "sitl" / "run-ch36"
HOME = S.HOME
MODES = {0: "MANUAL", 2: "STABILIZE", 5: "FBWA", 6: "FBWB", 7: "CRUISE", 10: "AUTO",
         11: "RTL", 12: "LOITER", 13: "TAKEOFF", 15: "GUIDED"}
MODE_ID = {v: k for k, v in MODES.items()}
COLS = ("t", "n", "e", "h", "vn", "ve", "vd", "aspd", "gspd", "thr", "roll", "pitch", "yaw",
        "nav_roll", "nav_pitch", "alt_err", "aspd_err", "xtrack", "seq", "mode", "armed",
        "s1", "s2", "s3", "s4", "wp_dist")

# full throttle = RD-3's thrust at 16 m/s per kilogram, on SITL's 2 kg model
T_RD3_16 = rd3.F.RD3_P_SHAFT_MAX * rd3.F.RD3_ETA_P / 16.0        # 10.3 N
T_SITL_FULL = 2.0 * 9.80665 / 0.7                                  # 28.0 N (SIM_Plane.cpp)
THR_MAX = round(100 * T_RD3_16 / rd3.mass() * 2.0 / T_SITL_FULL)   # 23 %
# take-off: RD-3's thrust falls from 17.3 N static to 10.3 N at 16 m/s; at 13 m/s, 11.6 N
T_RD3_13 = 17.3 + (T_RD3_16 - 17.3) * 13.0 / 16.0
TKOFF_THR = round(100 * T_RD3_13 / rd3.mass() * 2.0 / T_SITL_FULL)  # 26 %

PARAMS = dict(                                      # RD-3's ArduPlane set (R38, R178 ...)
    AIRSPEED_CRUISE=16, AIRSPEED_MIN=12, AIRSPEED_MAX=22, AIRSPEED_STALL=9.2,
    ROLL_LIMIT_DEG=45, PTCH_LIM_MAX_DEG=20, PTCH_LIM_MIN_DEG=-20,
    NAVL1_PERIOD=17, NAVL1_DAMPING=0.75, THR_MAX=THR_MAX, TRIM_THROTTLE=6,
    TECS_CLMB_MAX=3.0, TECS_SINK_MAX=3.0, TECS_SINK_MIN=1.3, TECS_SPDWEIGHT=1.0,
    TECS_PITCH_MAX=15, TKOFF_THR_MINACC=3, TKOFF_THR_DELAY=5, TKOFF_THR_MAX=TKOFF_THR,
    LAND_FLARE_ALT=3, LAND_FLARE_SEC=2, LAND_PITCH_DEG=2, TECS_LAND_ARSPD=12,
    TECS_LAND_SINK=0.25, LAND_PF_ALT=10, LAND_PF_ARSPD=12, LAND_DISARMDELAY=3,
    SERVO7_FUNCTION=1, RC7_OPTION=0, ARMING_CHECK=1, LOG_DISARMED=0, LOG_BACKEND_TYPE=0,
    RTL_AUTOLAND=2,                                 # RTL jumps to the DO_LAND_START landing
    SIM_WIND_DIR=0, SIM_WIND_SPD=0, SIM_WIND_TURB=0,
    # physics at 600 Hz, not 1,200: on the ground SITL resets the height every step but
    # keeps the upward speed, so a pod can sit 'stuck' with up to 1 mm per step of it
    # (1.2 m/s at 1,200 Hz), which cuts the wing's angle of attack; half that frees it.
    SIM_RATE_HZ=600,
)


class Plane(S.SITL):
    def __init__(self, name, frame="plane-catapult", params=None, speedup=8, instance=0,
                 home=HOME, model=None):
        self.name, self.speedup, self.inst, self.home = name, speedup, instance, home
        self.frame_str = frame
        self.model = model or json.loads((HERE / "results" / "rd3_sitl.json").read_text())
        p = dict(PARAMS)
        p.update(params or {})
        self.params = p
        self.proc, self.link = None, None
        self.rows, self.texts = [], []
        self.s = dict.fromkeys(COLS, 0.0)
        self.s.update(mode=-1, armed=0)
        self.on_tick = None
        self.servo = [0] * 8

    def start(self):
        run = RUN / self.name
        (run / "logs").mkdir(parents=True, exist_ok=True)
        for f in (run / "logs").glob("*.BIN"):
            f.unlink()
        (run / "rd3.json").write_text(json.dumps(self.model, indent=1))
        (run / "rd3.parm").write_text("".join(f"{k} {v}\n" for k, v in self.params.items()))
        defaults = f"{AP_DIR / 'Tools/autotest/models/plane.parm'},rd3.parm"
        h = self.home
        cmd = ["nice", "-n", "15", str(AP_BIN), "--model", f"{self.frame_str}:rd3.json",
               "--speedup", str(self.speedup), "-I", str(self.inst), "-w",
               "--defaults", defaults, "--home", f"{h[0]},{h[1]},{h[2]},0"]
        self.proc = subprocess.Popen(cmd, cwd=run, stdout=open(run / "sitl.log", "w"),
                                     stderr=subprocess.STDOUT, start_new_session=True)
        self.run = run
        time.sleep(2.0)
        self.link = gcs.Link(f"tcp:127.0.0.1:{5760 + 10 * self.inst}")
        self.link.wait_vehicle(90)
        self.link.heartbeat = self._hb_guard(self.link.heartbeat)
        for msg, hz in (("ATTITUDE", 20), ("GLOBAL_POSITION_INT", 20), ("SIMSTATE", 20),
                        ("VFR_HUD", 20), ("NAV_CONTROLLER_OUTPUT", 10),
                        ("SERVO_OUTPUT_RAW", 10), ("MISSION_CURRENT", 2)):
            gcs.set_interval(self.link, getattr(MAV, f"MAVLINK_MSG_ID_{msg}"), hz)
        return self

    def _take(self, m):
        k, s = m.get_type(), self.s
        if k == "ATTITUDE":
            s.update(t=m.time_boot_ms / 1000, roll=math.degrees(m.roll),
                     pitch=math.degrees(m.pitch), yaw=math.degrees(m.yaw))
            self.rows.append(tuple(s[c] for c in COLS))
            if self.on_tick:
                self.on_tick(s["t"])
        elif k == "SIMSTATE":
            n, e = S.ned(m.lat * 1e-7, m.lng * 1e-7, self.home)
            s.update(n=n, e=e)
        elif k == "GLOBAL_POSITION_INT":
            s.update(h=m.relative_alt / 1000, vn=m.vx / 100, ve=m.vy / 100, vd=m.vz / 100)
        elif k == "VFR_HUD":
            s.update(aspd=m.airspeed, gspd=m.groundspeed, thr=m.throttle)
        elif k == "NAV_CONTROLLER_OUTPUT":
            s.update(nav_roll=m.nav_roll, nav_pitch=m.nav_pitch, alt_err=m.alt_error,
                     aspd_err=m.aspd_error / 100, xtrack=m.xtrack_error, wp_dist=m.wp_dist)
        elif k == "MISSION_CURRENT":
            s.update(seq=m.seq)
        elif k == "SERVO_OUTPUT_RAW":
            self.servo = [getattr(m, f"servo{i}_raw") for i in range(1, 9)]
            s.update(s1=m.servo1_raw, s2=m.servo2_raw, s3=m.servo3_raw, s4=m.servo4_raw)
        elif k == "HEARTBEAT" and m.autopilot != MAV.MAV_AUTOPILOT_INVALID:
            s.update(mode=m.custom_mode,
                     armed=int(bool(m.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)))
        elif k == "STATUSTEXT":
            self.texts.append((round(s["t"], 2), m.text))

    def table(self, t_from=None):
        a = np.array(self.rows, dtype=float)
        if t_from is not None:
            a = a[a[:, 0] >= t_from]
        return {c: a[:, i] for i, c in enumerate(COLS)}

    def mode(self, name):
        self.link.mav.set_mode_send(1, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_ID[name])
        return self.run_until(lambda s: s["mode"] == MODE_ID[name], 10 * self.speedup)

    def command_int(self, cmd, p1=0, p2=0, p3=0, p4=0, x=0, y=0, z=0.0,
                    frame=MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT):
        self.link.mav.command_int_send(1, 1, frame, cmd, 0, 0, p1, p2, p3, p4, x, y, z)
        m = self.link.recv("COMMAND_ACK", 3.0, cond=lambda a: a.command == cmd)
        return None if m is None else m.result

    def launch(self):
        """Fire SITL's launcher: servo output 7 above 1,700 us (SERVO7_FUNCTION 1 = RC
        pass-through, so an RC override on channel 7 moves it)."""
        self.link.mav.rc_channels_override_send(1, 1, *([0] * 6), 2000, 0)

    def release(self):
        self.link.mav.rc_channels_override_send(1, 1, *([0] * 6), 1000, 0)


def latlon(n, e, home=HOME):
    lat = home[0] + math.degrees(n / 6378137.0)
    lon = home[1] + math.degrees(e / (6378137.0 * math.cos(math.radians(home[0]))))
    return lat, lon


def item(link, seq, cmd, n=0.0, e=0.0, alt=0.0, p=(0, 0, 0, 0),
         frame=MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, home=HOME):
    lat, lon = latlon(n, e, home)
    return link.mav.mission_item_int_encode(
        link.tsys, link.tcomp, seq, frame, cmd, 0, 1, *p,
        int(lat * 1e7), int(lon * 1e7), alt, MAV.MAV_MISSION_TYPE_MISSION)
