"""RD-2 in ArduCopter 4.7.3 SITL for the Chapter 40 labs: fly a test card, keep the log.

Builds on what earlier chapters made, without changing it:
    * Chapter 31's simulator wrapper (labs/ch31/sitl31.py) and its corrected frame file
      (labs/ch31/model/rd2_frame.py: battery current 14.99 A in the hover, 8.4 Ah);
    * Chapter 25's decision table and Chapter 39's bench file (labs/ch39/results/
      rd2_bench.parm), without the LiDAR that this simulator does not have;
    * the frame set EXPLICITLY: FRAME_CLASS 1, FRAME_TYPE 1 (quad X). Chapter 39 found
      that the earlier wrappers left copter.parm's FRAME_TYPE 0 (plus) in place.

New here: a little sensor noise on every flight (a real IMU is never silent), the
DataFlash log (.BIN) that the autopilot writes, and one standard test card that every
fault in Lab 40.3 is flown on. Each simulator runs under `nice -n 15`, at 10 times real
time, in its own process group in tools/sitl/run-ch40/<name>; only that group is stopped.
"""
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch31"))
sys.path.insert(0, str(ROOT / "labs" / "ch31" / "model"))
import sitl31 as S31                     # noqa: E402  Chapter 31's wrapper
import rd2_frame                         # noqa: E402  Chapter 31's corrected frame

S31.RUN = ROOT / "tools" / "sitl" / "run-ch40"
MAV = S31.MAV
# optional: a script that waits while the machine is busy (set DRONETECH_GUARD to use one)
GUARD = os.environ.get("DRONETECH_GUARD", "")

FRAME = dict(FRAME_CLASS=1, FRAME_TYPE=1)            # quad X, always explicit
HARDWARE_ONLY = {"RNGFND1_TYPE"}                     # R102: no LiDAR in this SITL
# the DataFlash log: Copter's default list plus attitude, rate and PIDs at loop rate
LOG_FAST = sum(1 << b for b in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 17))
LOG_NORMAL = LOG_FAST - 1                            # the same at 10 Hz (long flights)
# A living IMU. SITL's sensors are perfect unless told otherwise; with SIM_VIB_MOT_MAX set
# (any value turns it on) each motor shakes the IMU at its own rpm (1x) and blade pass
# (2x, SIM_VIB_MOT_HMNC 3), SIM_ACCn_RND m/s/s and SIM_GYRn_RND deg/s x throttle in size
# (AP_InertialSensor_SITL.cpp). SIM_VIB_MOT_MULT scales both: Lab 40.3's cracked prop.
# SIM_INS_THR_MIN 0.3: no motor noise below 30 % throttle, so that the landing detector
# (which wants a still IMU on the ground) works as on a real, softly mounted FC.
NOISE = dict(SIM_VIB_MOT_MAX=250, SIM_VIB_MOT_HMNC=3, SIM_ACC1_RND=1.5, SIM_ACC2_RND=1.5,
             SIM_GYR1_RND=4, SIM_GYR2_RND=4, SIM_INS_THR_MIN=0.3)
# a modern multi-constellation receiver sees more than SITL's default 10 satellites
GNSS = dict(SIM_GPS1_NUMSATS=16)


def bench_params():
    """Chapter 39's bench file as a dict (numbers kept as numbers)."""
    out = {}
    for line in (ROOT / "labs/ch39/results/rd2_bench.parm").read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            k, v = line.split()[:2]
            if k not in HARDWARE_ONLY:
                out[k] = float(v) if "." in v else int(v)
    return out


def guard():
    """Wait while the server is busy (the book shares it with live services)."""
    if GUARD and Path(GUARD).exists():
        subprocess.run(["bash", GUARD], check=False)


class Flight(S31.SITL):
    """One simulated RD-2 with its own folder, frame changes and parameters."""

    def __init__(self, name, params=None, frame=None, fast_log=True, speedup=10):
        f = rd2_frame.frame_json()
        f.update(frame or {})
        p = dict(bench_params())
        p.update(FRAME)
        p.update(NOISE)
        p.update(GNSS)
        p.update(LOG_BITMASK=LOG_FAST if fast_log else LOG_NORMAL, LOG_DISARMED=0,
                 LOG_FILE_DSRMROT=0)
        p.update(params or {})
        super().__init__(name, f, params=p, speedup=speedup)
        self.sticks = False                   # send centred RC sticks (Loiter, AltHold)
        self.marks = []                       # (sim time, label): the test card's steps

    def start(self):
        guard()
        return super().start()

    def beat(self):
        super().beat()
        if self.sticks and time.time() - getattr(self, "_rc", 0) > 0.05 / self.speedup:
            # roll, pitch, throttle, yaw centred: a pilot holding the sticks still
            ign = 65535
            self.link.mav.rc_channels_override_send(1, 1, 1500, 1500, 1500, 1500,
                                                    ign, ign, ign, ign)
            self._rc = time.time()

    def mark(self, label):
        self.marks.append((round(self.s["t"], 2), label))

    def set(self, **kw):
        for k, v in kw.items():
            self.set_param(k, v)

    def goto_wait(self, n, e, alt, tol=2.0, sim_timeout=90):
        self.goto(n, e, alt)

        def near(s):
            return math.hypot(s["en"] - n, s["ee"] - e) < tol and abs(-s["ed"] - alt) < 1.5
        return self.run_until(near, sim_timeout)

    def log_file(self):
        """The newest DataFlash log of this run (call after stop())."""
        logs = sorted((self.run / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
        return logs[-1] if logs else None

    def keep_log(self, dest):
        src = self.log_file()
        if src is None:
            return None
        dest = Path(dest)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dest)
        return dest


def test_card(f, inject=None, inject_at="hover", leg=60.0, alt=10.0, cut=None):
    """Test card F-1, the standard diagnostic flight (about 100 s):
        take off to 10 m (Guided), hold 15 s, fly 60 m north, hold 8 s, return,
        hold 5 s, land. `inject(f)` runs at the start of the first hold ("hover") or of
        the leg north ("leg"). `cut` (seconds into the leg) stops the autopilot in the
        air, as a brown-out does."""
    f.ready()
    f.mark("armed")
    f.takeoff(alt)
    f.mark("hover")
    if inject and inject_at == "hover":
        inject(f)
    f.run_for(15.0)
    f.mark("leg out")
    if inject and inject_at == "leg":
        inject(f)
    if cut is not None:
        f.goto(leg, 0.0, alt)
        f.run_for(cut)
        f.mark("power cut")
        f.stop()
        return f
    f.goto_wait(leg, 0.0, alt)
    f.mark("hold north")
    f.run_for(8.0)
    f.mark("leg back")
    f.goto_wait(0.0, 0.0, alt)
    f.run_for(5.0)
    f.mark("land")
    f.land_and_wait(90)
    f.mark("disarmed")
    f.run_for(5.0)          # the logger writes in blocks: give it time to write the disarm
    return f
