"""RD-2 in ArduCopter 4.7.3 SITL for the Chapter 31 labs: start, fly, record.

Builds on what earlier chapters made, without changing it:
    * Chapter 25's parameter table (labs/ch25/config/rd2_config.py) and Delhi home;
    * the RD-2 frame file, in the version chosen by the caller: Chapter 23's original
      or Chapter 31's corrected one (model/rd2_frame.py, Lab 31.1);
    * Chapter 28's MAVLink link (labs/ch28/gcs.py), here over TCP so nothing is dropped.

What is new is the recorder. Every ATTITUDE message (20 Hz of simulated time) adds a
row with the *true* state from the simulator (SIMSTATE) next to what the autopilot
believes (LOCAL_POSITION_NED, ATTITUDE) and what it does (motor outputs, battery). Times are the
autopilot's own clock, so a run at 10 times real speed gives the same rows as at 1x.
Each simulator runs under `nice -n 15` in its own process group; only that group is
stopped.
"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in (ROOT / "labs" / "ch28", ROOT / "labs" / "ch25" / "config",
          ROOT / "labs" / "ch23" / "sitl", ROOT / "labs" / "ch20", HERE / "model"):
    sys.path.insert(0, str(p))
import gcs                                       # noqa: E402  Chapter 28
import rd2_config as CFG                         # noqa: E402  Chapter 25
from pymavlink import mavutil                    # noqa: E402

MAV = mavutil.mavlink
AP_DIR = ROOT / "tools" / "sitl" / "ardupilot"
AP_BIN = AP_DIR / "build" / "sitl" / "bin" / "arducopter"
RUN = ROOT / "tools" / "sitl" / "run-ch31"
HOME = (28.6129, 77.2295, 216.0)                 # the book's Delhi home (Chapters 3, 22)
MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
         9: "LAND", 17: "BRAKE"}
MODE_ID = {v: k for k, v in MODES.items()}
VEL_ONLY = 0b0000_1101_1100_0111                 # SET_POSITION_TARGET: velocity only
POS_ONLY = 0b0000_1101_1111_1000                 # position only
COLS = ("t", "n", "e", "d", "vn", "ve", "vd", "en", "ee", "ed", "roll", "pitch", "yaw",
        "m1", "m2", "m3", "m4", "volt", "amp", "mah", "mode", "armed", "troll", "tpitch")


def ned(lat, lon, home=HOME):
    """Metres north and east of home (flat earth; fine within a few km)."""
    r = 6378137.0
    return (math.radians(lat - home[0]) * r,
            math.radians(lon - home[1]) * r * math.cos(math.radians(home[0])))


class SITL:
    def __init__(self, name, frame, params=None, speedup=5, instance=0, home=HOME,
                 model="x"):
        self.name, self.frame, self.speedup, self.inst, self.home = (
            name, frame, speedup, instance, home)
        self.model = model                       # SITL frame: "x", or "hexax" etc.
        p = dict(CFG.ap_params(sitl_only=True))
        p.update(SIM_BATT_VOLTAGE=16.8, LOG_DISARMED=0, BATT_MONITOR=4)
        p.update(params or {})
        self.params = p
        self.proc, self.link = None, None
        self.rows, self.texts = [], []
        self.s = dict.fromkeys(COLS, 0.0)
        self.s.update(mode=-1, armed=0)
        self.on_tick = None                      # called with sim time on every row
        self.servo = [0] * 8                     # latest SERVO_OUTPUT_RAW, outputs 1-8

    # -------------------------------------------------------------- start and stop
    def start(self):
        run = RUN / self.name
        (run / "logs").mkdir(parents=True, exist_ok=True)
        for f in (run / "logs").glob("*.BIN"):
            f.unlink()
        (run / "rd2_frame.json").write_text(json.dumps(self.frame, indent=1))
        (run / "rd2.parm").write_text("".join(f"{k} {v}\n" for k, v in self.params.items()))
        defaults = f"{AP_DIR / 'Tools/autotest/default_params/copter.parm'},rd2.parm"
        h = self.home
        cmd = ["nice", "-n", "15", str(AP_BIN), "--model", f"{self.model}:rd2_frame.json",
               "--speedup", str(self.speedup), "-I", str(self.inst), "-w",
               "--defaults", defaults, "--home", f"{h[0]},{h[1]},{h[2]},0"]
        self.proc = subprocess.Popen(cmd, cwd=run, stdout=open(run / "sitl.log", "w"),
                                     stderr=subprocess.STDOUT, start_new_session=True)
        self.run = run
        time.sleep(2.0)
        self.link = gcs.Link(f"tcp:127.0.0.1:{5760 + 10 * self.inst}")
        self.link.wait_vehicle(90)
        self.link.heartbeat = self._hb_guard(self.link.heartbeat)
        for msg, hz in (("ATTITUDE", 20), ("LOCAL_POSITION_NED", 20), ("SIMSTATE", 20),
                        ("SERVO_OUTPUT_RAW", 20), ("SYS_STATUS", 5), ("BATTERY_STATUS", 2),
                        ("EKF_STATUS_REPORT", 2)):
            gcs.set_interval(self.link, getattr(MAV, f"MAVLINK_MSG_ID_{msg}"), hz)
        return self

    def _hb_guard(self, beat):
        """gcs.Link beats once per wall second inside recv(); keep that, plus ours."""
        def f(force=False):
            beat(force=force or time.time() - self.link.last_hb >= 0.5 / self.speedup)
        return f

    def stop(self):
        if self.proc is None or self.proc.poll() is not None:
            return
        try:
            os.killpg(self.proc.pid, 15)         # only the group we started
            self.proc.wait(timeout=20)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, 9)
            except ProcessLookupError:
                pass

    def __enter__(self):
        return self.start()

    def __exit__(self, *a):
        self.stop()

    # -------------------------------------------------------------- reading
    def _take(self, m):
        k, s = m.get_type(), self.s
        if k == "ATTITUDE":
            s.update(t=m.time_boot_ms / 1000, roll=math.degrees(m.roll),
                     pitch=math.degrees(m.pitch), yaw=math.degrees(m.yaw))
            self.rows.append(tuple(s[c] for c in COLS))
            if self.on_tick:
                self.on_tick(s["t"])
        elif k == "SIMSTATE":
            n, e = ned(m.lat * 1e-7, m.lng * 1e-7, self.home)
            s.update(n=n, e=e, troll=math.degrees(m.roll), tpitch=math.degrees(m.pitch))
        elif k == "LOCAL_POSITION_NED":
            s.update(en=m.x, ee=m.y, ed=m.z, vn=m.vx, ve=m.vy, vd=m.vz, d=m.z)
        elif k == "SERVO_OUTPUT_RAW":
            s.update(m1=m.servo1_raw, m2=m.servo2_raw, m3=m.servo3_raw, m4=m.servo4_raw)
            self.servo = [getattr(m, f"servo{i}_raw") for i in range(1, 9)]
        elif k == "SYS_STATUS":
            s.update(volt=m.voltage_battery / 1000, amp=m.current_battery / 100)
        elif k == "BATTERY_STATUS":
            s.update(mah=m.current_consumed)
        elif k == "HEARTBEAT" and m.autopilot != MAV.MAV_AUTOPILOT_INVALID:
            s.update(mode=m.custom_mode,
                     armed=int(bool(m.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)))
        elif k == "STATUSTEXT":
            self.texts.append((round(s["t"], 2), m.text))

    def beat(self):
        """Our GCS heartbeat, once a second of *simulated* time: at 10x speed a heartbeat
        per wall second would be 10 s apart for the autopilot, longer than RD-2's 5 s
        GCS-loss limit (FS_GCS_TIMEOUT, R144), and it would fail safe."""
        now = time.time()
        if now - self.link.last_hb >= 0.5 / self.speedup:
            self.link.heartbeat(force=True)

    def pump(self, wall=0.05):
        """Read everything that arrives for `wall` seconds of real time."""
        t_end = time.time() + wall
        while (left := t_end - time.time()) > 0:
            self.beat()
            m = self.link.m.recv_match(blocking=True, timeout=min(left, 0.05))
            if m is not None and m.get_type() != "BAD_DATA":
                self._take(m)

    def run_for(self, sim_s, step=None):
        """Keep reading until `sim_s` seconds of simulated time have passed.
        `step(t)`, if given, runs after every read (to stream setpoints)."""
        t0 = self.s["t"]
        wall_end = time.time() + sim_s / self.speedup * 4 + 30
        while self.s["t"] - t0 < sim_s and time.time() < wall_end:
            self.pump(0.02)
            if step:
                step(self.s["t"])

    def run_until(self, cond, sim_timeout, step=None):
        t0 = self.s["t"]
        wall_end = time.time() + sim_timeout / self.speedup * 4 + 30
        while self.s["t"] - t0 < sim_timeout and time.time() < wall_end:
            self.pump(0.02)
            if step:
                step(self.s["t"])
            if cond(self.s):
                return True
        return False

    def table(self, t_from=None):
        a = np.array(self.rows, dtype=float)
        if t_from is not None:
            a = a[a[:, 0] >= t_from]
        return {c: a[:, i] for i, c in enumerate(COLS)}

    # -------------------------------------------------------------- commands
    def set_param(self, name, value, check=True):
        self.link.mav.param_set_send(1, 1, name.encode(), float(value),
                                     MAV.MAV_PARAM_TYPE_REAL32)
        if not check:
            return None
        m = self.link.recv("PARAM_VALUE", 5.0, cond=lambda p: p.param_id == name)
        return None if m is None else m.param_value

    def command(self, cmd, *p):
        r = gcs.command(self.link, cmd, *p)
        return r["name"]

    def mode(self, name):
        self.link.mav.set_mode_send(1, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_ID[name])
        return self.run_until(lambda s: s["mode"] == MODE_ID[name], 10 * self.speedup)

    def ready(self, sim_timeout=120):
        """Wait until the EKF uses GPS (as a pilot waits for 'EKF3 IMU0 is using GPS')."""
        def ok(s):
            return any("is using GPS" in t for _, t in self.texts) and s["t"] > 25
        return self.run_until(ok, sim_timeout)

    def arm(self, tries=10):
        for _ in range(tries):
            r = self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.run_for(1.0)
            if self.s["armed"]:
                return "ARMED"
        return r

    def takeoff(self, alt):
        self.mode("GUIDED")
        a = self.arm()
        self.command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        self.run_until(lambda s: -s["ed"] > alt - 0.3, 60)
        self.run_for(4.0)
        return a

    def velocity(self, vn, ve, vd=0.0):
        self.link.mav.set_position_target_local_ned_send(
            0, 1, 1, MAV.MAV_FRAME_LOCAL_NED, VEL_ONLY, 0, 0, 0, vn, ve, vd, 0, 0, 0, 0, 0)

    def goto(self, n, e, alt):
        self.link.mav.set_position_target_local_ned_send(
            0, 1, 1, MAV.MAV_FRAME_LOCAL_NED, POS_ONLY, n, e, -alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def land_and_wait(self, sim_timeout=120):
        self.mode("LAND")
        return self.run_until(lambda s: not s["armed"], sim_timeout)
