"""Shared helpers for the Chapter 24 labs: paths, RD-2's model and flight controller from
Chapters 20 and 23, runs, metrics and saving."""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parent
RESULTS = LAB / "results"
RESULTS.mkdir(exist_ok=True)
sys.path.insert(0, str(LAB))
sys.path.insert(0, str(LAB.parent / "ch23"))
sys.path.insert(0, str(LAB.parent / "ch20"))
import fcl                                              # noqa: E402  Chapter 23's helpers
from rd2fc import fc as FC                              # noqa: E402
from quadsim import sim as SM, model as MD, wind as WD   # noqa: E402

RD = MD.RD
DT = fcl.DT                  # 800 Hz simulation; controllers run at 400 Hz (every 2nd step)
LOOP_DT = 0.0025


def wind(speed, seed=3, t_end=60.0, from_deg=270.0):
    """Chapter 20's wind: steady from the west plus Dryden gusts (seed 3 as in Lab 20.1)."""
    return WD.Wind(speed, from_deg=from_deg, gusts=speed > 0, t_end=t_end, seed=seed)


def fly(ctrl, t_end, setpoint, P=None, x0=None, wind_fn=None, events=None, sim_every=2):
    """Fly any controller (callable (t, x, sp) -> duties, with .dt and .log) in Chapter 20's
    simulator. Returns the simulator log and the wall time per controller call (s)."""
    P = P or MD.Params()
    s = SM.Sim(P, x0=MD.state0([0, 0, -10.0]) if x0 is None else x0, dt=DT, wind=wind_fn)
    timed = Timed(ctrl)
    log = s.run(t_end, timed, setpoint, events=events, log_every=sim_every)
    return log, timed.per_call()


class Timed:
    """Wraps a controller and measures the wall time of its calls."""
    def __init__(self, ctrl):
        self.ctrl, self.dt, self.log = ctrl, ctrl.dt, getattr(ctrl, "log", {})
        self.n, self.total = 0, 0.0

    def __call__(self, t, x, sp):
        t0 = time.perf_counter()
        u = self.ctrl(t, x, sp)
        self.total += time.perf_counter() - t0
        self.n += 1
        return u

    def per_call(self):
        return self.total / max(self.n, 1)


def tilt_deg(q):
    """Angle between body z and the vertical, degrees, for quaternions (N, 4)."""
    q = np.atleast_2d(q)
    c = 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def track_metrics(log, ref_fn, t0=0.0, t1=None):
    """Position error against a reference ref_fn(t) -> (p, v, a, ...) over [t0, t1]."""
    t = log["t"]
    m = (t >= t0) & (t <= (t1 if t1 is not None else t[-1]))
    ref = np.array([ref_fn(tt)[0] for tt in t[m]])
    e = log["p"][m] - ref
    en = np.linalg.norm(e, axis=1)
    eh = np.linalg.norm(e[:, :2], axis=1)
    sat = np.mean(np.any((log["u"][m] > 0.995) | (log["u"][m] < 0.005), axis=1)) * 100
    dt = np.diff(t[m]).mean()
    energy = float(np.sum(log["v_bus"][m] * log["i_batt"][m]) * dt / 3600)
    return dict(rms=float(np.sqrt(np.mean(en ** 2))), max=float(en.max()),
                rms_h=float(np.sqrt(np.mean(eh ** 2))), rms_z=float(np.sqrt(np.mean(e[:, 2] ** 2))),
                tilt_max=float(tilt_deg(log["q"][m]).max()), sat_pct=float(sat),
                energy_wh=energy)


def save(name, data=None, **arrays):
    if arrays:
        np.savez_compressed(RESULTS / f"{name}.npz", **arrays)
    if data is not None:
        (RESULTS / f"{name}.json").write_text(json.dumps(data, indent=1, default=float))


def load(name):
    return json.loads((RESULTS / f"{name}.json").read_text())


step_info = fcl.step_info
G = RD.G
