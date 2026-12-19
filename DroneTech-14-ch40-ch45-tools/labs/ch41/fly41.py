"""RD-2 in ArduCopter 4.7.3 SITL for the Chapter 41 labs.

Chapter 40's flight (labs/ch40/fly40.py: Chapter 39's bench file, quad X set explicitly,
a living IMU, 16 satellites) in its own folder, tools/sitl/run-ch41/<name>. One thing is
added: the simulator's TRUE height above home and sink rate (the SIM_STATE message, 20 Hz),
kept next to the autopilot's estimate, because a falling, tumbling drone's estimate is
not what hits the ground.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch40"))
import fly40                                    # noqa: E402  Chapter 40

fly40.S31.RUN = ROOT / "tools" / "sitl" / "run-ch41"
MAV = fly40.MAV
MODES, MODE_ID = fly40.S31.MODES, fly40.S31.MODE_ID
MODES.setdefault(21, "SMART_RTL")
MODE_ID.setdefault("SMART_RTL", 21)


class Flight(fly40.Flight):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.truth = []                  # (time s, true height above home m, sink m/s)

    def start(self):
        r = super().start()
        fly40.S31.gcs.set_interval(self.link, MAV.MAVLINK_MSG_ID_SIM_STATE, 20)
        return r

    def _take(self, m):
        super()._take(m)
        if m.get_type() == "SIM_STATE":
            self.truth.append((self.s["t"], m.alt - self.home[2], m.vd))

    def texts_after(self, t0, word=""):
        return [(round(t - t0, 2), x) for t, x in self.texts if t >= t0 and word in x]
