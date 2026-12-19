"""A 2-D planning world for Chapter 34: one map and the planners of Section 34.3.

The map is RD-2's route from a village launch point to a solar plant, 800 m east by
500 m north, flown at a fixed 30 m. At that height only tall things matter: a telecom
tower with its guy wires, a brick-kiln chimney, a U of residential towers, and two
exclusion zones the drone must not enter (a red zone on the airspace map, and a
school the client asked us to keep away from). Obstacles are shapely polygons; every
planner sees them grown by RD-2's safety radius, the "configuration space" of
Section 34.3, and the grid planners also see them rasterised at 2 m.

    grid planners    dijkstra(), astar()        8-connected grid, heapq
    any-angle        shortcut()                 line-of-sight smoothing of a grid path
    exact            visgraph()                 visibility graph + Dijkstra (ArduPilot OA)
    sampling         rrt(), rrt_star()          continuous space, 1 m collision steps
    reactive         potential()                gradient descent on U_att + U_rep
    learning         qlearn()                   tabular Q-learning on a 10 m grid

Every planner returns a dict with the path (N x 2, metres), its length, the work it
did (cells expanded, samples drawn or environment steps) and the time it took.
"""
import heapq
import math
import time

import numpy as np
from scipy import ndimage
from shapely import geometry as G
from shapely import ops, prepared

W, H = 800.0, 500.0          # map size, metres (x east, y north)
CELL = 2.0                   # grid resolution, metres
R_SAFE = 5.0                 # RD-2's safety radius (Worked example 34.3)
START = (40.0, 60.0)         # village launch point
GOAL = (760.0, 440.0)        # first panel row of the solar plant


def world():
    """The obstacles as named shapely geometries (true size, not grown)."""
    u = ops.unary_union([G.box(505, 395, 520, 490),       # east tower of the U
                         G.box(430, 475, 520, 490),       # north tower
                         G.box(430, 395, 520, 410)])      # south tower: the U opens west
    return {
        "red zone": G.Polygon([(180, 120), (330, 120), (360, 250), (240, 290),
                               (170, 230)]),
        "school": G.Polygon([(300, 330), (380, 310), (395, 420), (310, 430)]),
        "telecom tower": G.Point(560, 150).buffer(25, quad_segs=8),  # guy wires
        "kiln chimney": G.Point(640, 330).buffer(8, quad_segs=8),
        "towers (U)": u,
    }


class Map:
    def __init__(self, r_safe=R_SAFE, cell=CELL, obstacles=None):
        self.obs = obstacles or world()
        self.r, self.cell = r_safe, cell
        self.union = ops.unary_union(list(self.obs.values()))
        self.grown = self.union.buffer(r_safe, quad_segs=4)
        self.pgrown = prepared.prep(self.grown)
        self.nx, self.ny = int(W / cell), int(H / cell)
        xs = (np.arange(self.nx) + 0.5) * cell
        ys = (np.arange(self.ny) + 0.5) * cell
        X, Y = np.meshgrid(xs, ys)               # [iy, ix]
        free_true = ~self._raster(self.union, X, Y)
        # distance from every cell centre to the nearest true obstacle, metres
        self.dist = ndimage.distance_transform_edt(free_true) * cell
        self.occ = self.dist <= r_safe           # the grown obstacles, rasterised
        self.X, self.Y = X, Y

    @staticmethod
    def _raster(geom, X, Y):
        from shapely import contains_xy
        return contains_xy(geom, X, Y)

    # ---------------------------------------------------------------- queries
    def cell_of(self, p):
        return (min(self.ny - 1, max(0, int(p[1] / self.cell))),
                min(self.nx - 1, max(0, int(p[0] / self.cell))))

    def centre(self, c):
        return ((c[1] + 0.5) * self.cell, (c[0] + 0.5) * self.cell)

    def free(self, p):
        if not (0 <= p[0] < W and 0 <= p[1] < H):
            return False
        return not self.occ[self.cell_of(p)]

    def seg_free(self, a, b, step=1.0):
        """True if the segment a-b stays clear of the grown obstacles (1 m steps)."""
        n = max(2, int(math.dist(a, b) / step) + 1)
        t = np.linspace(0.0, 1.0, n)
        x = a[0] + t * (b[0] - a[0])
        y = a[1] + t * (b[1] - a[1])
        if x.min() < 0 or y.min() < 0 or x.max() >= W or y.max() >= H:
            return False
        ix = np.minimum((x / self.cell).astype(int), self.nx - 1)
        iy = np.minimum((y / self.cell).astype(int), self.ny - 1)
        return not self.occ[iy, ix].any()

    def clearance(self, path):
        """Smallest distance from the path (sampled every 0.5 m) to a true obstacle."""
        best = math.inf
        line = G.LineString(path)
        for d in np.arange(0.0, line.length + 0.5, 0.5):
            best = min(best, self.union.distance(line.interpolate(d)))
        return best


def length(path):
    p = np.asarray(path)
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T)))


# -------------------------------------------------------------- grid search
MOVES = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def _grid_search(m, start, goal, weight):
    """Dijkstra (weight 0) or A* (weight >= 1 times the Euclidean distance)."""
    t0 = time.perf_counter()
    s, g = m.cell_of(start), m.cell_of(goal)
    h = (lambda c: 0.0) if weight == 0 else (
        lambda c: weight * m.cell * math.hypot(c[0] - g[0], c[1] - g[1]))
    best = {s: 0.0}
    parent = {s: None}
    openq = [(h(s), 0.0, s)]
    closed = set()
    while openq:
        f, cost, c = heapq.heappop(openq)
        if c in closed:
            continue
        closed.add(c)
        if c == g:
            break
        for dy, dx in MOVES:
            n = (c[0] + dy, c[1] + dx)
            if not (0 <= n[0] < m.ny and 0 <= n[1] < m.nx) or m.occ[n] or n in closed:
                continue
            if dy and dx and (m.occ[c[0] + dy, c[1]] or m.occ[c[0], c[1] + dx]):
                continue                          # no cutting a blocked corner
            nc = cost + m.cell * (1.4142135623730951 if dy and dx else 1.0)
            if nc < best.get(n, math.inf):
                best[n] = nc
                parent[n] = c
                heapq.heappush(openq, (nc + h(n), nc, n))
    path, c = [], g
    while c is not None:
        path.append(m.centre(c))
        c = parent.get(c)
    path = [tuple(start)] + path[::-1][1:-1] + [tuple(goal)]
    return dict(path=np.array(path), length=length(path), work=len(closed),
                ms=1e3 * (time.perf_counter() - t0), closed=closed)


def dijkstra(m, start=START, goal=GOAL):
    return _grid_search(m, start, goal, 0)


def astar(m, start=START, goal=GOAL, weight=1.0):
    return _grid_search(m, start, goal, weight)


def shortcut(m, path):
    """Any-angle smoothing: from each kept point, jump to the farthest visible one."""
    t0 = time.perf_counter()
    p = [tuple(x) for x in path]
    out, i = [p[0]], 0
    while i < len(p) - 1:
        j = len(p) - 1
        while j > i + 1 and not m.seg_free(p[i], p[j]):
            j -= 1
        out.append(p[j])
        i = j
    return dict(path=np.array(out), length=length(out), work=len(p),
                ms=1e3 * (time.perf_counter() - t0))


# -------------------------------------------------------------- visibility graph
def visgraph(m, start=START, goal=GOAL, extra=0.5):
    """Exact shortest path around the grown polygons: nodes are their corners."""
    t0 = time.perf_counter()
    corners = m.union.buffer(m.r + extra, quad_segs=4)
    polys = list(corners.geoms) if hasattr(corners, "geoms") else [corners]
    nodes = [tuple(start), tuple(goal)]
    for poly in polys:
        for x, y in list(poly.exterior.coords)[:-1]:
            if 0 <= x < W and 0 <= y < H:
                nodes.append((x, y))
    n = len(nodes)
    inner = prepared.prep(m.union.buffer(m.r, quad_segs=4))
    adj = [[] for _ in range(n)]
    tests = 0
    for i in range(n):
        for j in range(i + 1, n):
            tests += 1
            seg = G.LineString([nodes[i], nodes[j]])
            if not inner.intersects(seg):
                d = math.dist(nodes[i], nodes[j])
                adj[i].append((j, d))
                adj[j].append((i, d))
    dist, par = [math.inf] * n, [-1] * n
    dist[0] = 0.0
    q = [(0.0, 0)]
    while q:
        d, i = heapq.heappop(q)
        if d > dist[i]:
            continue
        if i == 1:
            break
        for j, w in adj[i]:
            if d + w < dist[j]:
                dist[j], par[j] = d + w, i
                heapq.heappush(q, (d + w, j))
    path, i = [], 1
    while i != -1:
        path.append(nodes[i])
        i = par[i]
    path = path[::-1]
    return dict(path=np.array(path), length=length(path), work=tests, nodes=n,
                edges=sum(len(a) for a in adj) // 2, ms=1e3 * (time.perf_counter() - t0))


# -------------------------------------------------------------- sampling planners
def rrt(m, start=START, goal=GOAL, seed=0, step=10.0, goal_bias=0.05, max_iter=20000):
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    pts = np.zeros((max_iter + 2, 2))
    par = np.full(max_iter + 2, -1)
    pts[0] = start
    n = 1
    for it in range(max_iter):
        q = np.array(goal) if rng.random() < goal_bias else rng.random(2) * (W, H)
        i = int(np.argmin(np.sum((pts[:n] - q) ** 2, axis=1)))
        d = math.dist(pts[i], q)
        new = q if d <= step else pts[i] + (q - pts[i]) * step / d
        if not m.seg_free(tuple(pts[i]), tuple(new)):
            continue
        pts[n], par[n] = new, i
        n += 1
        if math.dist(new, goal) <= step and m.seg_free(tuple(new), goal):
            pts[n], par[n] = goal, n - 1
            n += 1
            path, k = [], n - 1
            while k != -1:
                path.append(tuple(pts[k]))
                k = par[k]
            path = path[::-1]
            return dict(path=np.array(path), length=length(path), work=it + 1, nodes=n,
                        ms=1e3 * (time.perf_counter() - t0), tree=(pts[:n], par[:n]))
    return dict(path=None, length=math.inf, work=max_iter, nodes=n,
                ms=1e3 * (time.perf_counter() - t0), tree=(pts[:n], par[:n]))


def rrt_star(m, start=START, goal=GOAL, seed=0, step=10.0, iters=4000, radius=30.0):
    """RRT*: choose the cheapest parent nearby and rewire neighbours through the new
    point. Runs a fixed number of samples and returns the best path to the goal."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    pts = np.zeros((iters + 1, 2))
    par = np.full(iters + 1, -1)
    cost = np.zeros(iters + 1)
    pts[0] = start
    n = 1
    first = None
    for it in range(iters):
        q = np.array(goal) if rng.random() < 0.05 else rng.random(2) * (W, H)
        d2 = np.sum((pts[:n] - q) ** 2, axis=1)
        i = int(np.argmin(d2))
        d = math.sqrt(d2[i])
        new = q if d <= step else pts[i] + (q - pts[i]) * step / d
        if not m.free(tuple(new)):
            continue
        near = np.nonzero(np.sum((pts[:n] - new) ** 2, axis=1) <= radius ** 2)[0]
        best_j, best_c = -1, math.inf
        for j in near[np.argsort(cost[near])]:
            c = cost[j] + math.dist(pts[j], new)
            if c < best_c and m.seg_free(tuple(pts[j]), tuple(new)):
                best_j, best_c = j, c
                break                                   # sorted by cost: first is near-best
        if best_j < 0:
            continue
        pts[n], par[n], cost[n] = new, best_j, best_c
        for j in near:                                  # rewire
            c = best_c + math.dist(pts[j], new)
            if c + 1e-9 < cost[j] and m.seg_free(tuple(new), tuple(pts[j])):
                par[j] = n
                cost[j] = c
        n += 1
        if first is None and math.dist(new, goal) <= step:
            first = it + 1
    # best node that can see the goal
    d = np.hypot(*(pts[:n] - goal).T)
    cand = [k for k in np.argsort(cost[:n] + d) if d[k] <= step and
            m.seg_free(tuple(pts[k]), goal)]
    if not cand:
        return dict(path=None, length=math.inf, work=iters, nodes=n, first=first,
                    ms=1e3 * (time.perf_counter() - t0))
    k = cand[0]
    path = [tuple(goal)]
    while k != -1:
        path.append(tuple(pts[k]))
        k = par[k]
    path = path[::-1]
    return dict(path=np.array(path), length=length(path), work=iters, nodes=n,
                first=first, ms=1e3 * (time.perf_counter() - t0), tree=(pts[:n], par[:n]))


# -------------------------------------------------------------- potential field
def potential(m, start=START, goal=GOAL, k_att=1.0, eta=4.0e5, rho0=40.0, step=1.0,
              max_steps=3000):
    """Gradient descent on U = k_att/2 d_goal^2 (capped to a cone far away) plus
    eta/2 (1/rho - 1/rho0)^2 within rho0 of an obstacle (rho from the true
    obstacles). Stops at the goal, or when 100 steps make less than 2 m progress."""
    t0 = time.perf_counter()
    rho = np.maximum(m.dist, 0.5)
    urep = np.where(rho < rho0, 0.5 * eta * (1 / rho - 1 / rho0) ** 2, 0.0)
    gy, gx = np.gradient(urep, m.cell)

    def grad(p):
        iy, ix = m.cell_of(p)
        dg = np.array(p) - goal
        dn = np.linalg.norm(dg)
        att = k_att * dg if dn < 50 else k_att * 50 * dg / dn   # parabolic near, cone far
        return att + np.array([gx[iy, ix], gy[iy, ix]])

    p = np.array(start, float)
    path = [p.copy()]
    for k in range(max_steps):
        g = grad(p)
        p = p - step * g / max(np.linalg.norm(g), 1e-9)
        path.append(p.copy())
        if math.dist(p, goal) < 2.0:
            path.append(np.array(goal))
            return dict(path=np.array(path), length=length(path), work=k + 1,
                        reached=True, ms=1e3 * (time.perf_counter() - t0))
        if k >= 100 and math.dist(path[-1], path[-101]) < 2.0:
            break
    return dict(path=np.array(path), length=length(path), work=len(path) - 1,
                reached=False, stuck_at=[round(float(v), 1) for v in p],
                ms=1e3 * (time.perf_counter() - t0))


# -------------------------------------------------------------- Q-learning
def qlearn(m, start=START, goal=GOAL, cell=10.0, episodes=5000, alpha=1.0, gamma=1.0,
           eps0=0.3, seed=0, max_len=5000, check_every=25, q0=-5000.0):
    """Tabular Q-learning on a coarse grid. Reward: minus the step length; hitting an
    obstacle or the edge costs 50 and leaves the drone where it was. The world is
    deterministic, so the learning rate alpha is 1. Q starts at q0: -5000, below every
    true value ("pessimistic"), so only the epsilon-random moves explore; q0 = 0 is
    "optimistic" and, with no discount, any untried move anywhere keeps the values
    near the start too hopeful (Lab 34.1 shows it never settles). Every check_every
    episodes the greedy policy is flown, using only moves it has tried; records how
    many episodes and environment steps pass before that path is no more than 2 %
    longer than A* on the same coarse grid."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    cm = Map(m.r, cell, m.obs)
    ref = astar(cm, start, goal)["length"]
    s0, g = cm.cell_of(start), cm.cell_of(goal)
    Q = np.full((cm.ny, cm.nx, 8), float(q0))   # q0 = 0 optimistic; q0 << -path pessimistic
    tried = np.zeros((cm.ny, cm.nx, 8), bool)
    steps = 0
    hit = None
    curve = []

    def move(s, a):
        dy, dx = MOVES[a]
        n = (s[0] + dy, s[1] + dx)
        if not (0 <= n[0] < cm.ny and 0 <= n[1] < cm.nx) or cm.occ[n]:
            return s, -50.0
        return n, -cell * (1.4142135623730951 if dy and dx else 1.0)

    def greedy():
        s, L = s0, 0.0
        for _ in range(max_len):
            if s == g:
                return L
            if not tried[s].any():
                return math.inf
            n, r = move(s, int(np.argmax(np.where(tried[s], Q[s], -np.inf))))
            if n == s:
                return math.inf
            L, s = L - r, n
        return math.inf

    for ep in range(1, episodes + 1):
        eps = max(0.02, eps0 * (1 - ep / episodes))
        s = s0
        for _ in range(max_len):
            a = int(rng.integers(8)) if rng.random() < eps else int(np.argmax(Q[s]))
            n, r = move(s, a)
            tried[s][a] = True
            steps += 1
            target = r if n == g else r + gamma * np.max(Q[n])
            Q[s][a] += alpha * (target - Q[s][a])
            s = n
            if s == g:
                break
        if ep % check_every == 0:
            L = greedy()
            curve.append((ep, steps, L))
            if hit is None and L <= 1.02 * ref:
                hit = dict(episodes=ep, steps=steps, length=L)
    return dict(ref=ref, hit=hit, curve=np.array(curve), work=steps, cells=cm.nx * cm.ny,
                ms=1e3 * (time.perf_counter() - t0))
