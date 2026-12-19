"""Shared helpers for the Chapter 23 labs: paths, RD-2's settings, and a run() wrapper around
Chapter 20's simulator and the rd2fc flight controller."""
import json
import math
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parent
RESULTS = LAB / "results"
RESULTS.mkdir(exist_ok=True)
sys.path.insert(0, str(LAB))
sys.path.insert(0, str(LAB.parent / "ch20"))
from rd2fc import fc as FC, params as PR          # noqa: E402
from quadsim import sim as SM, model as MD, wind as WD   # noqa: E402

RD = PR.RD
DT = 0.00125                 # simulation step (800 Hz): the 400 Hz loop runs every 2nd step
DT_FAST = 0.0005             # 2 kHz, for the vibration labs (gyro filters at 2 kHz)

# RD-2's own values where it differs from ArduCopter's defaults (worked out in Chapter 23):
#   MOT_THST_EXPO from the thrust curve at full battery (params.fit_expo: 0.067)
#   MOT_BAT_VOLT_MAX / MIN = 4.2 / 3.3 V per cell for the 4S Li-ion packs
#   MOT_THST_HOVER = the hover thrust share the controller learns (about 0.44 at half charge)
RD2_MOTORS = dict(MOT_THST_EXPO=0.07, MOT_BAT_VOLT_MAX=16.8, MOT_BAT_VOLT_MIN=13.2,
                  MOT_THST_HOVER=0.44)


# RD-2's rate gains (Section 23.8): Chapter 21's design in ArduPilot's units, pitch scaled by
# Iyy/Ixx, with the gyro filter raised to 40 Hz once the harmonic notch removes the vibration
RD2_RATE = dict(ATC_RAT_RLL_P=0.09, ATC_RAT_RLL_I=0.09, ATC_RAT_RLL_D=0.0036,
                ATC_RAT_PIT_P=0.12, ATC_RAT_PIT_I=0.12, ATC_RAT_PIT_D=0.0050,
                INS_GYRO_FILTER=40.0)


def params(**changes):
    p = dict(RD2_MOTORS)
    p.update(changes)
    return p


def run(t_end, setpoint, prm=None, dt=DT, P=None, x0=None, wind=None, vib=0.0, notch=None,
        events=None, v_rest=None, log_every=1, sim_every=1, seed=23):
    """Fly RD-2 with the flight controller. Returns (sim log, controller log, fc)."""
    P = P or MD.Params()
    fc = FC.FlightController(prm if prm is not None else params(), dt, P, vib=vib,
                             notch=notch, seed=seed, log_every=log_every, v_rest=v_rest)
    s = SM.Sim(P, x0=x0, dt=dt, wind=wind)
    log = s.run(t_end, fc, setpoint, events=events, log_every=sim_every)
    return log, fc.fc_log(), fc


def external_moment(fn):
    """Add an external moment fn(t, x) (N m, body axes) to the model, e.g. a snagged line or a
    hand holding one arm; set deriv.t from the setpoint function. Returns (deriv, undo)."""
    orig = MD.deriv

    def deriv(P, x, u, wind=np.zeros(3)):
        dx = orig(P, x, u, wind)
        dx[10:13] += P.inv_inertia @ np.asarray(fn(deriv.t, x), float)
        return dx
    deriv.t = 0.0
    MD.deriv = deriv
    return deriv, lambda: setattr(MD, "deriv", orig)


def save(name, data=None, **arrays):
    if arrays:
        np.savez_compressed(RESULTS / f"{name}.npz", **arrays)
    if data is not None:
        (RESULTS / f"{name}.json").write_text(json.dumps(data, indent=1))


def step_info(t, y, t0, target, y0=0.0):
    """10-90 % rise time, overshoot (%) and 5 % settling time of a step from y0 to target."""
    m = t >= t0
    t, y = t[m] - t0, (y[m] - y0) / (target - y0)
    r10 = t[np.argmax(y >= 0.1)]
    r90 = t[np.argmax(y >= 0.9)]
    over = max(0.0, (y.max() - 1) * 100)
    out = np.where(np.abs(y - 1) > 0.05)[0]
    settle = t[out[-1] + 1] if len(out) and out[-1] + 1 < len(t) else float("nan")
    return dict(rise=float(r90 - r10), overshoot=float(over), settle=float(settle))
