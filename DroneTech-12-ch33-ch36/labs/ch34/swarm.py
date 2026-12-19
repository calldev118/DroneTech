"""Many drones (Section 34.8): a drone show's first move, its set-up errors, and a flock.

A show's drones stand on a ground grid and must reach the points of the first picture
in the sky. Which drone goes to which point is an assignment problem: minimising the
sum of the squared distances (the Hungarian method, scipy's linear_sum_assignment)
and flying everyone in straight lines, starting and stopping together, keeps the
paths apart when the start points and the goal points are each well spaced (Turpin,
Mohta, Michael and Kumar, Autonomous Robots 2014, "CAPT"). Any other order can make
paths cross.

replay() repeats the set-up errors of the Orlando show of 21 December 2024 (NTSB
DCA25LA065: show centre about 5 m off, heading about 7 degrees off, two drones left
with the old centre) on a 100-drone show: each drone finds its slot by its own
RTK position against the uploaded centre and heading, then flies that slot's path.
"""
import math

import numpy as np
from scipy.optimize import linear_sum_assignment

SPACING = 2.0          # ground grid spacing, m (ASSUMED; shows use 1.5-3 m)
N_SIDE = 10            # 10 x 10 = 100 drones
T_MOVE = 20.0          # seconds for the first move


def grid(centre=(0.0, 0.0), heading_deg=0.0, n=N_SIDE, spacing=SPACING):
    """Ground grid, north-east metres, rotated by the show heading about its centre."""
    k = (np.arange(n) - (n - 1) / 2) * spacing
    N, E = np.meshgrid(k, k, indexing="ij")
    p = np.c_[N.ravel(), E.ravel()]
    h = math.radians(heading_deg)
    R = np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]])
    return p @ R.T + np.asarray(centre)


def first_frame(centre=(0.0, 0.0), heading_deg=0.0, n=100):
    """A wheel facing the audience to the south: a vertical picture in the east-up
    plane, 40 m north of the grid, hub 60 m up: rim 48 points, 24 spokes of 2, hub 4."""
    pts = []
    for k in range(48):
        a = 2 * math.pi * k / 48
        pts.append((22.0 * math.cos(a), 22.0 * math.sin(a)))
    for k in range(24):
        a = 2 * math.pi * k / 24
        for r in (8.0, 15.0):
            pts.append((r * math.cos(a), r * math.sin(a)))
    for a in (0, math.pi / 2, math.pi, 3 * math.pi / 2):
        pts.append((2.5 * math.cos(a), 2.5 * math.sin(a)))
    pts = np.array(pts[:n])
    h = math.radians(heading_deg)
    e, up = pts[:, 0], pts[:, 1] + 60.0
    north = np.full(len(pts), 40.0)
    ne = np.c_[north * math.cos(h) - e * math.sin(h), north * math.sin(h) + e * math.cos(h)]
    return np.c_[ne + np.asarray(centre), up]


def capt(start, goal):
    """Assignment minimising the sum of squared distances (3-D)."""
    S = np.c_[start, np.zeros(len(start))] if start.shape[1] == 2 else start
    D = ((S[:, None, :] - goal[None, :, :]) ** 2).sum(-1)
    _, col = linear_sum_assignment(D)
    return col


def min_jerk(s):
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def fly_straight(start, goal, assign, steps=200):
    """Positions (steps x N x 3) when every drone flies a straight line to its goal,
    all starting and stopping together with the same minimum-jerk timing."""
    S = np.c_[start, np.zeros(len(start))]
    G = goal[assign]
    s = min_jerk(np.linspace(0, 1, steps))[:, None, None]
    return S[None] + s * (G - S)[None]


def min_separation(P, ignore_first=0.0):
    """Smallest distance between any two drones over the move, and when (0..1)."""
    best, when, pair = math.inf, 0.0, None
    k0 = int(ignore_first * len(P))
    iu = np.triu_indices(P.shape[1], 1)
    for k in range(k0, len(P)):
        X = P[k]
        d = np.sqrt(((X[:, None, :] - X[None, :, :]) ** 2).sum(-1))[iu]
        j = int(np.argmin(d))
        if d[j] < best:
            best, when, pair = float(d[j]), k / (len(P) - 1), (int(iu[0][j]), int(iu[1][j]))
    return best, when, pair


def conflicts(P, limit=1.0):
    """Pairs of drones that come closer than `limit` metres at any time."""
    iu = np.triu_indices(P.shape[1], 1)
    bad = np.zeros(len(iu[0]), bool)
    for X in P:
        d = np.sqrt(((X[:, None, :] - X[None, :, :]) ** 2).sum(-1))[iu]
        bad |= d < limit
    return int(bad.sum())


def replay(offset=(0.0, 5.0), heading_err=7.0, stale=2, seed=0):
    """Orlando's errors on our show. The truth: the grid stands at the true centre and
    heading. The upload: centre off by `offset` metres, heading off by heading_err
    degrees, and `stale` drones still holding the old (true) centre. Every drone takes
    the slot nearest to its RTK position in the grid it was told about, and flies
    that slot's path; the paths were planned (CAPT) for the uploaded show."""
    rng = np.random.default_rng(seed)
    true_pos = grid()                                    # where the drones really stand
    up_c, up_h = np.asarray(offset), heading_err
    plan_start = grid(up_c, up_h)
    plan_goal = first_frame(up_c, up_h)
    plan = capt(plan_start, plan_goal)                    # slot k -> goal plan[k]
    old = set(rng.choice(len(true_pos), stale, replace=False).tolist()) if stale else set()
    slot = np.empty(len(true_pos), int)
    goals = np.empty((len(true_pos), 3))
    old_start, old_goal = grid(), first_frame()
    old_plan = capt(old_start, old_goal)
    for i, p in enumerate(true_pos):
        if i in old:                                     # still on the old centre
            k = int(np.argmin(np.linalg.norm(old_start - p, axis=1)))
            slot[i], goals[i] = k, old_goal[old_plan[k]]
        else:
            k = int(np.argmin(np.linalg.norm(plan_start - p, axis=1)))
            slot[i], goals[i] = k, plan_goal[plan[k]]
    S = np.c_[true_pos, np.zeros(len(true_pos))]
    s = min_jerk(np.linspace(0, 1, 200))[:, None, None]
    P = S[None] + s * (goals - S)[None]
    claimed = np.bincount(slot[[i for i in range(len(slot)) if i not in old]],
                          minlength=len(plan_start))
    off = np.linalg.norm(true_pos - plan_start[slot], axis=1)
    return dict(P=P, slot=slot, old=sorted(old), claimed=claimed, offset_from_slot=off,
                goals=goals)


def prelaunch_check(true_pos, plan_start, tol=0.5):
    """What should have stopped the show: every drone within tol of a slot of the
    uploaded grid, every slot claimed exactly once, and the grid's measured heading
    (fitted to the drones' RTK positions) equal to the uploaded heading."""
    d = np.linalg.norm(true_pos[:, None, :] - plan_start[None, :, :], axis=2)
    nearest = d.min(axis=1)
    claims = np.bincount(d.argmin(axis=1), minlength=len(plan_start))
    rows = true_pos.reshape(N_SIDE, N_SIDE, 2)
    v = (rows[:, -1] - rows[:, 0]).mean(axis=0)          # along a row: the east axis
    measured = math.degrees(math.atan2(v[1], v[0])) - 90.0
    pr = plan_start.reshape(N_SIDE, N_SIDE, 2)
    u = (pr[:, -1] - pr[:, 0]).mean(axis=0)
    uploaded = math.degrees(math.atan2(u[1], u[0])) - 90.0
    return dict(worst_offset_m=float(nearest.max()),
                drones_off_slot=int((nearest > tol).sum()),
                slots_unclaimed=int((claims == 0).sum()),
                slots_doubled=int((claims > 1).sum()),
                heading_error_deg=float(((uploaded - measured + 180) % 360) - 180),
                passed=bool((nearest <= tol).all() and (claims == 1).all()))
