"""Chapter 26's simulators: PX4 with RD-2's own modules, ArduPilot with RD-2's Lua scripts.

Builds on Chapter 25's labs/ch25/sitl/sitl.py (same RD-2 numbers, same Delhi home, same
recorder) and changes three things:

  PX4Dev   runs the PX4 built by labs/ch26/build/build_px4.sh (with rd2_tfmini and
           rd2_watch), feeds rd2_tfmini from TfminiPty, starts both modules from the
           pxh> console and logs their topics (etc/logging/logger_topics.txt)
  APDev    runs ArduCopter SITL with two simulated TFmini sensors on SERIAL4 and SERIAL5
           and RD-2's Lua scripts in the run folder's scripts/
  TfminiPty  a TFmini-S on a pseudo-terminal: 9-byte frames at 100 Hz, 115200 baud
           (a pty has no baud rate; the timing comes from this thread), with faults

Everything runs under `nice` in tools/sitl/run-ch26, and only processes started here stop.
"""
import math
import os
import random
import struct
import sys
import threading
import time
import tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "labs" / "ch25" / "sitl"))
import sitl as S                                       # noqa: E402  Chapter 25

S.RUN = ROOT / "tools" / "sitl" / "run-ch26"
S.PX4_BUILD = S.RUN / "px4-build"
MAV = S.MAV
SCRIPTS = HERE.parent / "ardupilot" / "scripts"


def tf_frame(dist_cm, strength, temp_raw=2304):
    """One TFmini-S frame (temp_raw 2304 = 32 degC with degC = raw / 8 - 256)."""
    b = struct.pack("<BBHHH", 0x59, 0x59, dist_cm & 0xFFFF, strength, temp_raw)
    return b + bytes([sum(b) & 0xFF])


class TfminiPty(threading.Thread):
    """A TFmini-S on a pty. source() gives the true distance in m (or None)."""

    def __init__(self, source, rate_hz=100.0, max_m=12.0):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)                         # no line discipline on binary data
        self.path = os.ttyname(self.slave)
        self.source, self.rate, self.max_m = source, rate_hz, max_m
        self.fault, self.stuck_m, self.noise_p = None, 2.0, 0.0
        self.sent = self.inserted = 0
        self.rng = random.Random(26)
        self._stop = threading.Event()

    def run(self):
        t_next = time.time()
        while not self._stop.is_set():
            d = self.source()
            if d is not None:
                if self.fault == "stuck":
                    frame = tf_frame(int(self.stuck_m * 100), 1500)
                elif self.fault == "weak" or d > self.max_m:
                    frame = tf_frame(0xFFFF, 40)      # strength < 100: "no reading"
                else:
                    cm = max(10, int(round(d * 100 + self.rng.gauss(0, 1.0))))
                    frame = tf_frame(cm, 1200)
                if self.noise_p and self.rng.random() < self.noise_p:
                    k = self.rng.randrange(10)        # a random byte somewhere in the frame
                    frame = frame[:k] + bytes([self.rng.randrange(256)]) + frame[k:]
                    self.inserted += 1
                try:
                    os.write(self.master, frame)
                    self.sent += 1
                except OSError:
                    pass
            t_next += 1.0 / self.rate
            time.sleep(max(0.0, t_next - time.time()))

    def stop(self):
        self._stop.set()


class PX4Dev(S.PX4SIH):
    name = "PX4 + RD-2 modules"

    def __init__(self, params=None, speed=1, lidar=True):
        super().__init__(params)
        self.speed, self.lidar = speed, lidar
        self.z = self.z0 = None
        self.roll = self.pitch = 0.0
        self.pty = None

    def lidar_truth(self):
        if self.z is None or self.z0 is None:
            return None
        h = -(self.z - self.z0)
        return max(0.10, h) / max(0.5, math.cos(self.roll) * math.cos(self.pitch))

    def start(self):
        S.SPEEDUP = self.speed
        # extra topics for the log: PX4 reads <rootfs>/etc/logging/logger_topics.txt, and in
        # SITL the run folder's etc/ is a link to the build's etc/
        logging = S.PX4_BUILD / "etc" / "logging"
        logging.mkdir(parents=True, exist_ok=True)
        (logging / "logger_topics.txt").write_text("rd2_watch 0\ndistance_sensor 0\n")
        super().start()
        if self.lidar:
            self.pty = TfminiPty(self.lidar_truth)
            self.pty.start()
            self.shell(f"rd2_tfmini start -d {self.pty.path}")
        self.shell("rd2_watch start")
        self.interval(MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50)
        self.interval(MAV.MAVLINK_MSG_ID_ATTITUDE, 50)

    def record(self, msg):
        super().record(msg)
        k = msg.get_type()
        if k == "LOCAL_POSITION_NED" and msg.get_srcSystem() == self.m.target_system:
            self.z = msg.z
            if self.z0 is None or not getattr(self, "armed", False):
                self.z0 = msg.z                         # ground level before take-off
        elif k == "ATTITUDE" and msg.get_srcSystem() == self.m.target_system:
            self.roll, self.pitch = msg.roll, msg.pitch

    def console(self, line, wait=1.0):
        """Run a pxh> command and return what it printed (from px4.log)."""
        log = self.run / "px4.log"
        n0 = log.stat().st_size
        self.shell(line)
        self.pump(wait)
        with open(log, "rb") as f:
            f.seek(n0)
            return f.read().decode(errors="replace")

    def stop(self):
        if self.pty is not None:
            self.pty.stop()
        super().stop()


class APDev(S.ArduPilotSITL):
    """ArduCopter SITL with two simulated TFmini-S on SERIAL4/5 and RD-2's Lua scripts."""
    name = "ArduPilot + RD-2 Lua"

    def __init__(self, params=None, speed=5, scripts=()):
        super().__init__(params)
        self.speed, self.scripts = speed, list(scripts)

    def start(self):
        import json
        import autotune_sitl as AT                     # Chapter 23's RD-2 frame file
        S.SPEEDUP = self.speed
        run = S.RUN / "ap"
        (run / "logs").mkdir(parents=True, exist_ok=True)
        for f in (run / "logs").glob("*.BIN"):
            f.unlink()
        sd = run / "scripts"                           # ArduPilot loads every .lua here
        sd.mkdir(exist_ok=True)
        for f in sd.glob("*.lua"):
            f.unlink()
        for name in self.scripts:
            (sd / name).write_text((SCRIPTS / name).read_text())
        (run / "rd2_sitl.json").write_text(json.dumps(AT.frame_json(), indent=1))
        p = dict(S.CFG.ap_params(sitl_only=True))
        p.update(SIM_BATT_VOLTAGE=16.8, LOG_DISARMED=0, BATT_MONITOR=4)
        p.update(self.params)
        (run / "rd2.parm").write_text("".join(f"{k} {v}\n" for k, v in p.items()))
        cmd = ["nice", "-n", "15", str(S.AP_DIR / "build" / "sitl" / "bin" / "arducopter"),
               "--model", "x:rd2_sitl.json", "--speedup", str(S.SPEEDUP), "-I0", "-w",
               "--defaults",
               f"{S.AP_DIR / 'Tools/autotest/default_params/copter.parm'},rd2.parm",
               "--home", f"{S.HOME[0]},{S.HOME[1]},{S.HOME[2]},0",
               "--serial4=sim:benewake_tfmini", "--serial5=sim:benewake_tfmini"]
        self.proc = S.subprocess.Popen(cmd, cwd=run, stdout=open(run / "sitl.log", "w"),
                                       stderr=S.subprocess.STDOUT, start_new_session=True)
        time.sleep(2)
        self.m = S.mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        self.wait_heartbeat()
        for msg_id, hz in ((MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
                           (MAV.MAVLINK_MSG_ID_SIMSTATE, 10),
                           (MAV.MAVLINK_MSG_ID_SYS_STATUS, 2)):
            self.interval(msg_id, hz)
        self.run = run
