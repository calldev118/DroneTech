"""Lab 39.4: why the props-off tests come first. RD-2's first hover, with build mistakes.

Chapter 20's simulator (labs/ch20/quadsim) flies RD-2 off the ground to a 1 m hover with its
placeholder cascade controller, once correctly and once with each mistake a bench test is
meant to catch. The controller is told nothing about the mistake, just as the real one is not:

    ok          everything right
    plus        the autopilot mixes for a "+" frame on RD-2's X frame (FRAME_TYPE 0 on an X:
                Lab 39.3's finding); the controller's motor map is turned 45 degrees
    swap13      the signal leads of motors 1 and 3 are swapped (front-right <-> front-left)
    spin1       motor 1 runs the wrong way, with a propeller made for that way (it still
                lifts; only its reaction torque is reversed)
    board90     the flight controller is mounted turned 90 degrees and nobody told it
    board180    ... turned 180 degrees (arrow pointing backwards)

No real drone is perfect, so every run has the same small upsets: the drone starts on ground
2 degrees out of level, and a 1.5 m/s side gust arrives 2 s after the start. For each run:
the time the drone leaves the ground, the largest tilt, and the time it passes 60 degrees of
tilt or 180 deg/s of yaw (half a turn a second: out of control in practice) or comes back
down onto the ground tilted more than 20 degrees, measured from lift-off.
Writes
results/first_hover.json and results/first_hover.npz (time series for Figure 39.x).

    tools/venv/bin/python labs/ch39/first_hover.py        # about 30 s
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch20"))
import rd2model as RD                                    # noqa: E402
from quadsim import model as MD, ctrl as C, sim as S     # noqa: E402
from rotlib import q_mul                                 # noqa: E402

T_END = 12.0
TILT0 = 2.0                        # deg, uneven ground at the start (roll)
GUST = (2.0, 1.5)                  # s, m/s: a step of side wind (from the west, blowing east)
YAW_LIMIT = 180.0                  # deg/s
HOVER = -1.0                       # m, NED z of the first hover (1 m up)
CASES = ["ok", "plus", "swap13", "spin1", "board90", "board180"]
LABELS = {"ok": "all correct", "plus": "+ mixer on X frame", "swap13": "motors 1 and 3 swapped",
          "spin1": "motor 1 spins backwards", "board90": "board turned 90 deg",
          "board180": "board turned 180 deg"}


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


class Mistake:
    """Wraps the controller: what it measures (board turned by `board` degrees about z) and
    where its outputs go (`perm`: physical motor i gets the controller's output perm[i])."""

    def __init__(self, ctrl, board=0.0, perm=None):
        self.ctrl, self.dt, self.perm = ctrl, ctrl.dt, perm
        a = math.radians(board) / 2
        self.q_m = np.array([math.cos(a), 0.0, 0.0, math.sin(a)])   # board -> body
        self.R_m = rz(board)
        self.board = board
        self.log = {}

    def __call__(self, t, x, sp):
        x2 = x.copy()
        if self.board:
            x2[6:10] = q_mul(x[6:10], self.q_m)          # what the board's AHRS reports
            x2[10:13] = self.R_m.T @ x[10:13]            # what its gyros report
        u = self.ctrl(t, x2, sp)
        self.log = self.ctrl.log
        return u if self.perm is None else u[self.perm]


def build(case):
    P = MD.Params()                                      # the real drone
    P_ctrl = MD.Params()                                 # what the autopilot believes
    board, perm = 0.0, None
    if case == "plus":
        P_ctrl = P_ctrl.copy(r=(rz(45.0) @ P.r.T).T)     # + frame = X turned 45 degrees
    elif case == "swap13":
        perm = [2, 1, 0, 3]
    elif case == "spin1":
        P = P.copy(spin=np.array([-1.0, 1.0, -1.0, -1.0]))
    elif case == "board90":
        board = 90.0
    elif case == "board180":
        board = 180.0
    ctrl = Mistake(C.Cascade(P_ctrl), board, perm)
    return P, ctrl


def fly(case):
    P, ctrl = build(case)
    a = math.radians(TILT0) / 2
    x0 = MD.state0([0.0, 0.0, 0.0], P.n, w_rotor=1500 * RD.RPM2RAD,
                   q=(math.cos(a), math.sin(a), 0.0, 0.0))
    gust = lambda t: np.array([0.0, GUST[1] if t >= GUST[0] else 0.0, 0.0])   # noqa: E731
    sim = S.Sim(P, x0, dt=0.002, wind=gust)
    log = sim.run(T_END, ctrl, lambda t: {"pos": [0.0, 0.0, HOVER], "yaw": 0.0}, log_every=5)
    t = log["t"]
    q = log["q"]
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2), -1, 1)))
    yaw_rate = np.degrees(log["w"][:, 2])
    alt = -log["p"][:, 2]
    up = np.nonzero(alt > 0.02)[0]
    t_lift = float(t[up[0]]) if len(up) else float("nan")
    hit = np.zeros_like(alt, bool)                       # back on the ground, tilted
    if len(up) and (alt > 0.3).any():
        k_hi = np.nonzero(alt > 0.3)[0][0]
        hit[k_hi:] = (alt[k_hi:] < 0.02) & (tilt[k_hi:] > 20.0)
    bad = np.nonzero((tilt > 60.0) | (np.abs(yaw_rate) > YAW_LIMIT) | hit)[0]
    t_bad = float(t[bad[0]]) if len(bad) else None
    air = alt > 0.02
    res = dict(case=case, label=LABELS[case], t_lift=t_lift,
               max_tilt=float(tilt[air].max()) if air.any() else 0.0,
               max_yaw_rate=float(np.abs(yaw_rate).max()),
               t_crash=t_bad, after_lift=None if t_bad is None else t_bad - t_lift,
               alt_at_crash=None if t_bad is None else float(alt[bad[0]]),
               alt_end=float(alt[-1]), max_alt=float(alt.max()))
    series = dict(t=t, tilt=tilt, yaw_rate=yaw_rate, alt=alt)
    return res, series


def main():
    RES.mkdir(exist_ok=True)
    out, arrays = [], {}
    for case in CASES:
        r, s = fly(case)
        out.append(r)
        for k, v in s.items():
            arrays[f"{case}_{k}"] = v
        crash = ("no" if r["t_crash"] is None else
                 f"{r['after_lift']:.2f} s after lift-off at {r['alt_at_crash']:.2f} m")
        print(f"{r['label']:26s} lift-off {r['t_lift']:.2f} s, max tilt {r['max_tilt']:6.1f} deg,"
              f" max yaw rate {r['max_yaw_rate']:6.0f} deg/s, crash: {crash}")
    (RES / "first_hover.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "first_hover.npz", **arrays)


if __name__ == "__main__":
    main()
