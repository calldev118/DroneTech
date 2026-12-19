"""Lab 34.6: many drones, one sky.

Part 1, a 100-drone show on paper (swarm.py, no simulator):
    capt       the first move from a 10 x 10 grid (2 m apart) to a wheel 60 m up,
               assigned by minimum sum of squared distances (CAPT)
    naive      the same move in index order
    orlando    the set-up errors of NTSB DCA25LA065 on our show: centre 5 m off,
               heading 7 degrees off, two drones on the old centre
    check      the pre-launch check that would have stopped it, on the bad and the
               good set-up
    margins    the 100 shows with random small set-up errors: how large an error the
               show survives (no pair closer than 1 m)

Part 2, four RD-2s in ArduCopter 4.7.3 SITL at real speed (so their clocks agree),
homes 3 m apart in a row. The fleet takes off to 20 m, then changes formation to a
2 x 2 square 30 m north (8 m sides, 25 m up) along straight, time-synchronised
minimum-jerk paths streamed at 10 Hz (position, velocity, acceleration):
    worst      the assignment that maximises the squared distances (paths cross)
    capt       back to the row, then the CAPT assignment
The true positions (SIMSTATE) give the separations.

    tools/sitl/venv/bin/python labs/ch34/swarm_lab.py          # about 5 minutes
    tools/sitl/venv/bin/python labs/ch34/swarm_lab.py paper    # part 1 only
Writes results/swarm.json and results/swarm.npz (Figures 34.10 and 34.11).
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment

import swarm as W

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"


def paper():
    res, arr = {}, {}
    S, G = W.grid(), W.first_frame()
    d = lambda X: float(np.min([np.linalg.norm(X[i] - X[j])          # noqa: E731
                                for i in range(len(X)) for j in range(i)]))
    res["show"] = dict(drones=len(S), spacing_m=W.SPACING, start_min_sep=d(S),
                       goal_min_sep=round(d(G), 2))
    t0 = time.time()
    a = W.capt(S, G)
    res["capt_ms"] = round(1e3 * (time.time() - t0), 1)
    for name, asg in (("capt", a), ("naive", np.arange(len(S)))):
        P = W.fly_straight(S, G, asg)
        sep, when, pair = W.min_separation(P)
        res[name] = dict(min_sep_m=round(sep, 3), at_fraction=round(when, 2),
                         pairs_under_1m=W.conflicts(P, 1.0),
                         sum_sq=round(float(((np.c_[S, np.zeros(len(S))] - G[asg]) ** 2)
                                            .sum()), 0))
        arr[f"{name}_P"] = P[::10].astype(np.float32)
    res["capt"]["bound_m"] = round(min(res["show"]["start_min_sep"],
                                       res["show"]["goal_min_sep"]) / math.sqrt(2), 3)
    r = W.replay()
    sep, when, pair = W.min_separation(r["P"])
    claims = np.bincount(r["claimed"])
    res["orlando"] = dict(min_sep_m=round(sep, 3), pairs_under_1m=W.conflicts(r["P"], 1.0),
                          stale_drones=r["old"],
                          slots_claimed_by=dict(enumerate(claims.tolist())),
                          worst_drone_to_slot_m=round(float(r["offset_from_slot"].max()), 2))
    arr["orlando_P"] = r["P"][::10].astype(np.float32)
    res["check_bad"] = W.prelaunch_check(W.grid(), W.grid((0.0, 5.0), 7.0))
    res["check_good"] = W.prelaunch_check(W.grid(), W.grid())
    # how much set-up error does the show survive?
    rng = np.random.default_rng(0)
    rows = []
    for off in (0.0, 0.25, 0.5, 1.0, 2.0, 5.0):
        for herr in (0.0, 1.0, 2.0, 7.0):
            bad = 0
            for _ in range(5):
                ang = rng.uniform(0, 2 * math.pi)
                rr = W.replay(offset=(off * math.cos(ang), off * math.sin(ang)),
                              heading_err=herr, stale=0, seed=int(rng.integers(1e6)))
                bad = max(bad, W.conflicts(rr["P"], 1.0))
            rows.append((off, herr, bad))
    res["tolerance"] = [dict(offset_m=o, heading_deg=h, worst_pairs_under_1m=b)
                        for o, h, b in rows]
    res["capt_random"] = capt_random()
    arr["S"], arr["G"] = S, G
    return res, arr


def capt_random(trials=300, n=30, delta=3.0, seed=1):
    """The CAPT bound on random cases: start points and goal points each at least
    `delta` apart in a 40 m cube; the closest approach on the synchronised straight
    paths divided by the spacing never falls below 1/sqrt(2)."""
    rng = np.random.default_rng(seed)
    iu = np.triu_indices(n, 1)

    def spaced():
        pts = []
        while len(pts) < n:
            p = rng.uniform(0, 40, 3)
            if all(np.linalg.norm(p - q) >= delta for q in pts):
                pts.append(p)
        return np.array(pts)

    def gaps(X):
        return np.sqrt(((X[:, None] - X[None]) ** 2).sum(-1))[iu]
    worst = math.inf
    for _ in range(trials):
        S, G = spaced(), spaced() + np.array([10.0, 0.0, 0.0])
        _, c = linear_sum_assignment(((S[:, None] - G[None]) ** 2).sum(-1))
        P = S[None] + np.linspace(0, 1, 101)[:, None, None] * (G[c] - S)[None]
        m = min(gaps(X).min() for X in P)
        worst = min(worst, m / min(gaps(S).min(), gaps(G).min()))
    return dict(trials=trials, robots=n, worst_ratio=round(worst, 3),
                bound=round(1 / math.sqrt(2), 3))


# ----------------------------------------------------------------- four RD-2s in SITL
def fleet_flight():
    import sim34 as X
    n = 4
    homes = [X.latlon(0.0, 3.0 * k) + (X.HOME[2],) for k in range(n)]
    offs = np.array([(0.0, 3.0 * k) for k in range(n)])         # home k in the common frame
    F = [X.rd2(f"swarm-{k}", speedup=1, instance=k, home=homes[k]) for k in range(n)]
    rec = []

    def pump(wall):
        end = time.time() + wall
        while time.time() < end:
            for s in F:
                s.pump(0.003)

    def until(cond, wall, every=None):
        end = time.time() + wall
        while time.time() < end:
            for s in F:
                s.pump(0.003)
            if every:
                every()
            if all(cond(s) for s in F):
                return True
        return False

    def record():
        now = time.time()
        if rec and now - rec[-1][0] < 0.1:
            return
        rec.append([now] + [v for k, s in enumerate(F) for v in
                            (s.s["n"] + offs[k][0], s.s["e"] + offs[k][1], -s.s["ed"])])
    try:
        for k, s in enumerate(F):            # keep beating for the ones already up:
            s.start()                        # FS_GCS_TIMEOUT is 5 s (R144)
            end = time.time() + 0.5
            while time.time() < end:
                for q in F[:k + 1]:
                    q.pump(0.003)
        until(lambda s: any("is using GPS" in t for _, t in s.texts) and s.s["t"] > 25, 150)
        for s in F:
            s.link.mav.set_mode_send(1, X.MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                     X.S.MODE_ID["GUIDED"])
        until(lambda s: s.s["mode"] == X.S.MODE_ID["GUIDED"], 20)
        for _ in range(10):
            for s in F:
                if not s.s["armed"]:
                    s.link.mav.command_long_send(1, 1, X.MAV.MAV_CMD_COMPONENT_ARM_DISARM,
                                                 0, 1, 0, 0, 0, 0, 0, 0)
            if until(lambda s: s.s["armed"], 2.0):
                break
        for s in F:
            s.link.mav.command_long_send(1, 1, X.MAV.MAV_CMD_NAV_TAKEOFF, 0,
                                         0, 0, 0, 0, 0, 0, 20.0)
        t_air = [s.s["t"] for s in F]
        until(lambda s: -s.s["ed"] > 19.5, 60, every=record)
        pump(3.0)

        line = np.c_[offs, np.full(n, 20.0)]
        sq = np.array([(26.0, 0.5), (26.0, 8.5), (34.0, 0.5), (34.0, 8.5)])
        square = np.c_[sq, np.full(n, 25.0)]
        D = ((line[:, None, :] - square[None, :, :]) ** 2).sum(-1)
        _, a_capt = linear_sum_assignment(D)
        _, a_worst = linear_sum_assignment(-D)
        moves = [("worst", line, square[a_worst]), ("back", square[a_worst], line),
                 ("capt", line, square[a_capt])]
        out = {}
        T = 15.0
        for name, A, B in moves:
            t_go = time.time()
            marks = [len(rec)]
            last = [0.0]

            def stream():
                t = time.time() - t_go
                if t - last[0] < 0.1:
                    return
                last[0] = t
                s_ = min(max(t / T, 0.0), 1.0)
                f = W.min_jerk(s_)
                fd = (30 * s_ ** 2 - 60 * s_ ** 3 + 30 * s_ ** 4) / T
                fdd = (60 * s_ - 180 * s_ ** 2 + 120 * s_ ** 3) / T ** 2
                for k, s in enumerate(F):
                    p = A[k] + f * (B[k] - A[k])
                    loc = p.copy()
                    loc[:2] -= offs[k]
                    X.send_pva(s, loc, fd * (B[k] - A[k]), fdd * (B[k] - A[k]))
                record()
            until(lambda s: False, T + 6.0, every=stream)
            marks.append(len(rec))
            R = np.array(rec[marks[0]:marks[1]])
            P = R[:, 1:].reshape(len(R), n, 3)
            sep = min(float(np.linalg.norm(P[:, i] - P[:, j], axis=1).min())
                      for i in range(n) for j in range(i))
            hsep = min(float(np.linalg.norm(P[:, i, :2] - P[:, j, :2], axis=1).min())
                       for i in range(n) for j in range(i))
            end_err = float(np.max(np.linalg.norm(P[-1] - B, axis=1)))
            plan_sep = min(float(np.linalg.norm(
                (A[i] + W.min_jerk(np.linspace(0, 1, 200))[:, None] * (B[i] - A[i]))
                - (A[j] + W.min_jerk(np.linspace(0, 1, 200))[:, None] * (B[j] - A[j])),
                axis=1).min()) for i in range(n) for j in range(i))
            out[name] = dict(planned_min_sep_m=round(plan_sep, 2), flown_min_sep_m=round(sep, 2),
                             flown_min_horizontal_sep_m=round(hsep, 2),
                             end_error_m=round(end_err, 2),
                             sum_sq=round(float(((A - B) ** 2).sum()), 1))
            print(name, out[name], flush=True)
        for s in F:
            s.link.mav.set_mode_send(1, X.MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                     X.S.MODE_ID["LAND"])
        until(lambda s: not s.s["armed"], 90, every=record)
        out["alarms"] = [(k, round(t - t_air[k], 1), x) for k, s in enumerate(F)
                         for t, x in s.texts if "ailsafe" in x]   # s after take-off
    finally:
        for s in F:
            s.stop()
    R = np.array(rec)
    return out, R


def main():
    res, arr = paper()
    print(json.dumps({k: v for k, v in res.items() if k != "tolerance"}, indent=1))
    print([r for r in res["tolerance"] if r["worst_pairs_under_1m"] == 0][-3:])
    if not (len(sys.argv) > 1 and sys.argv[1] == "paper"):
        res["sitl"], arr["fleet"] = fleet_flight()
    elif (OUT / "swarm.json").exists():                  # keep the last flight
        res["sitl"] = json.loads((OUT / "swarm.json").read_text()).get("sitl")
        arr["fleet"] = np.load(OUT / "swarm.npz")["fleet"]
    (OUT / "swarm.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "swarm.npz", **arr)


if __name__ == "__main__":
    main()
