"""A village site for Lab 38.2, made from numbers so that every map can be checked.

The site is 140 m x 100 m (x east, y north, z up, metres). It has a gentle slope, a
cluster of houses with flat and gabled roofs whose plots are marked with lime powder (as
villagers do before a SVAMITVA survey), trees, a road, three fields with crop rows, a
gravel stockpile (Section 38.8) and ten ground markers: five ground control points (GCPs)
and five check points. Heights live on a 5 cm grid, colours on a 2.5 cm grid.

render() photographs the site with a pinhole camera from any pose by marching each pixel's
ray down to the height grid, then shading by the sun (with cast shadows) and adding sensor
noise. Everything is seeded, so the same site and photos come back on every run.
"""

import math
from pathlib import Path

import numpy as np

try:
    import cv2
except ImportError:                                    # tools/venv has no OpenCV
    cv2 = None

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / "tools" / "cache" / "ch38"
W_SITE, H_SITE = 140.0, 100.0
DZ, DT = 0.05, 0.025                                 # height and colour grid spacing (m)
SUN_AZ, SUN_EL = math.radians(135.0), math.radians(50.0)      # from the south-east
STOCK = dict(x=108.0, y=24.0, r=9.0, h=5.0)          # cone: volume pi r^2 h / 3
GCPS = {"G1": (8.0, 8.0), "G2": (132.0, 8.0), "G3": (132.0, 92.0), "G4": (8.0, 92.0),
        "G5": (70.0, 50.0)}
CHECKS = {"C1": (40.0, 20.0), "C2": (100.0, 60.0), "C3": (35.0, 50.0),
          "C4": (120.0, 45.0), "C5": (85.0, 88.0)}


def ground(x, y):
    """Bare earth: a 2 % slope to the east, a shallow swale and a low mound (m)."""
    return (0.02 * x + 0.6 * np.sin(x / 23.0) * np.cos(y / 31.0)
            + 0.8 * np.exp(-((x - 30.0) ** 2 + (y - 25.0) ** 2) / 300.0))


class _Noise:
    """Value noise: random grids of cell, cell/2 ... pixels, upsampled and summed (0..1).
    The random grids are drawn once; rows are evaluated on demand (strip by strip)."""

    def __init__(self, shape, cell, rng, octaves=4):
        self.layers, amp, self.tot = [], 1.0, 0.0
        for _ in range(octaves):
            g = rng.random((shape[0] // cell + 2, shape[1] // cell + 2)).astype(np.float32)
            self.layers.append((g, cell, amp))
            self.tot += amp
            amp *= 0.55
            cell = max(cell // 2, 1)
        self.nx = shape[1]

    def rows(self, r0, r1):
        out = np.zeros((r1 - r0, self.nx), np.float32)
        for g, cell, amp in self.layers:
            yy = np.arange(r0, r1, dtype=np.float32) / cell
            xx = np.arange(self.nx, dtype=np.float32) / cell
            y0, x0 = yy.astype(int), xx.astype(int)
            fy, fx = (yy - y0)[:, None], (xx - x0)[None, :]
            a, b = g[y0][:, x0], g[y0][:, x0 + 1]
            c, d = g[y0 + 1][:, x0], g[y0 + 1][:, x0 + 1]
            out += amp * ((a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy)
        return out / self.tot


def _houses(rng):
    """Ten houses in the village (abadi) area: x0, y0, w, d, height, roof type, colour."""
    out = []
    for i, (x0, y0) in enumerate(((12, 60), (26, 61), (40, 59), (13, 76), (28, 77),
                                  (43, 75), (55, 64), (54, 80), (16, 89), (34, 90))):
        w, d = rng.uniform(7, 10), rng.uniform(6, 8)
        h = rng.uniform(3.0, 6.0)
        gable = i % 3 == 1
        col = (np.array([0.62, 0.33, 0.24]) if gable else
               np.array([0.70, 0.70, 0.66]) * rng.uniform(0.85, 1.1))
        out.append((x0, y0, w, d, h, gable, col))
    return out


def _trees(rng):
    pts = [(65, 70), (62, 90), (8, 40), (20, 42), (50, 40), (90, 8), (128, 70),
           (75, 30), (4, 70), (66, 55), (124, 95), (95, 42)]
    return [(x, y, rng.uniform(2.0, 3.4), rng.uniform(5.0, 8.0)) for x, y in pts]


def build(seed=38):
    """Height grid (5 cm) and colour grid (2.5 cm) of the site; cached as .npz."""
    CACHE.mkdir(parents=True, exist_ok=True)
    f = CACHE / f"site_{seed}.npz"
    if f.exists():
        d = np.load(f)
        return d["dem"], d["ground"], d["tex"]
    rng = np.random.default_rng(seed)
    nx, ny = int(W_SITE / DZ) + 1, int(H_SITE / DZ) + 1
    xs, ys = np.arange(nx) * DZ, np.arange(ny) * DZ
    X, Y = np.meshgrid(xs, ys)
    g = ground(X, Y).astype(np.float32)
    dem = g.copy()
    for x0, y0, w, d, h, gable, _c in _houses(rng):
        m = (X >= x0) & (X <= x0 + w) & (Y >= y0) & (Y <= y0 + d)
        base = float(g[m].max())
        if gable:                                       # ridge along x, 1.5 m high
            roof = base + h + 1.5 * (1 - np.abs(Y - (y0 + d / 2)) / (d / 2))
        else:
            roof = np.full_like(dem, base + h)
            roof += np.where((X - x0 - w + 1.6) ** 2 + (Y - y0 - 1.6) ** 2 < 0.8, 1.0, 0)
        dem = np.where(m, roof, dem)
    rng_t = np.random.default_rng(seed + 1)
    for x0, y0, r, h in _trees(rng_t):
        r2 = (X - x0) ** 2 + (Y - y0) ** 2
        crown = h * np.sqrt(np.clip(1 - r2 / r ** 2, 0, 1)) ** 0.6
        dem = np.maximum(dem, np.where(r2 < r ** 2, g + crown, dem))
    s = STOCK
    rr = np.hypot(X - s["x"], Y - s["y"])
    dem = np.maximum(dem, g + np.clip(s["h"] * (1 - rr / s["r"]), 0, None))
    tex = _texture(seed, rng)
    np.savez_compressed(f, dem=dem.astype(np.float32), ground=g, tex=tex)
    return dem.astype(np.float32), g, tex


def _texture(seed, rng, strip=400):
    """Colours (uint8 RGB) on the 2.5 cm grid, built strip by strip to save memory."""
    nx, ny = int(W_SITE / DT) + 1, int(H_SITE / DT) + 1
    N1 = _Noise((ny, nx), 64, rng, 5)                  # 1.6 m down to 10 cm
    N2 = _Noise((ny, nx), 8, rng, 3)                   # 20 cm down to 5 cm
    houses = _houses(np.random.default_rng(seed))
    trees = _trees(np.random.default_rng(seed + 1))
    out = np.empty((ny, nx, 3), np.uint8)
    for r0 in range(0, ny, strip):
        r1 = min(r0 + strip, ny)
        X, Y = np.meshgrid(np.arange(nx, dtype=np.float32) * DT,
                           np.arange(r0, r1, dtype=np.float32) * DT)
        out[r0:r1] = _paint(X, Y, N1.rows(r0, r1), N2.rows(r0, r1), houses, trees)
    return out


def _paint(X, Y, n1, n2, houses, trees):
    soil = np.array([0.55, 0.45, 0.33], np.float32)
    tex = soil[None, None, :] * (0.65 + 0.6 * n1[..., None]) * (0.55 + 0.9 * n2[..., None])
    fields = ((X > 72) & (Y > 44), (X > 72) & (Y < 34) & ~((X > 95) & (Y < 37)),
              (X < 62) & (Y < 34))
    for k, m in enumerate(fields):
        if not m.any():
            continue
        ang, sp = (0.0, 1.2, 0.5)[k], (0.45, 0.6, 0.35)[k]
        u = X * math.cos(ang) + Y * math.sin(ang)
        rows = 0.5 + 0.5 * np.sin(2 * math.pi * u / sp)
        green = np.array([0.25, 0.48, 0.18], np.float32) * (0.6 + 0.4 * n1[..., None]
                                                            + 0.6 * n2[..., None])
        mix = (rows * (0.6 + 0.4 * n2))[..., None]
        tex = np.where(m[..., None], tex * (1 - mix) + green * mix, tex)
    road = (Y > 36.5) & (Y < 41.5)
    grey = np.array([0.5, 0.48, 0.45], np.float32) * (0.65 + 0.7 * n2[..., None])
    tex = np.where(road[..., None], grey, tex)
    for x0, y0, w, d, _h, gable, col in houses:
        e = ((np.abs(X - (x0 - 1.5)) < 0.06) | (np.abs(X - (x0 + w + 1.5)) < 0.06)) & \
            (Y > y0 - 1.5) & (Y < y0 + d + 1.5)
        e |= ((np.abs(Y - (y0 - 1.5)) < 0.06) | (np.abs(Y - (y0 + d + 1.5)) < 0.06)) & \
            (X > x0 - 1.5) & (X < x0 + w + 1.5)
        tex = np.where(e[..., None], np.float32(0.93), tex)     # lime-powder plot line
        m = (X >= x0) & (X <= x0 + w) & (Y >= y0) & (Y <= y0 + d)
        if not m.any():
            continue
        roof = col.astype(np.float32)[None, None, :] * (0.75 + 0.5 * n2[..., None])
        if gable:
            roof = roof * (0.8 + 0.2 * (np.sin(X * 2 * math.pi / 0.3) > 0))[..., None]
        tex = np.where(m[..., None], roof, tex)
    for x0, y0, r, _h in trees:
        m = (X - x0) ** 2 + (Y - y0) ** 2 < r ** 2
        leaf = np.array([0.16, 0.32, 0.12], np.float32) * (0.5 + 0.9 * n2[..., None])
        tex = np.where(m[..., None], leaf, tex)
    s = STOCK
    m = np.hypot(X - s["x"], Y - s["y"]) < s["r"]
    gravel = np.array([0.6, 0.57, 0.52], np.float32) * (0.6 + 0.8 * n2[..., None])
    tex = np.where(m[..., None], gravel, tex)
    for pts, kind in ((GCPS, "gcp"), (CHECKS, "check")):
        for x0, y0 in pts.values():
            dx, dy = X - x0, Y - y0
            sq = (np.abs(dx) < 0.5) & (np.abs(dy) < 0.5)
            if not sq.any():
                continue
            if kind == "gcp":                          # 1 m checkerboard
                v = np.where((dx > 0) ^ (dy > 0), 0.05, 0.95)
            else:                                      # white square, black centre
                v = np.where((np.abs(dx) < 0.2) & (np.abs(dy) < 0.2), 0.05, 0.95)
            tex = np.where(sq[..., None], v[..., None].astype(np.float32), tex)
    return (np.clip(tex, 0, 1) * 255).astype(np.uint8)


def bilinear(grid, d, x, y):
    """Sample grid (spacing d, origin 0) at world x, y (any shape), clamped at the edges.
    OpenCV's remap does it fastest (tools/sitl/venv); NumPy otherwise."""
    if cv2 is not None and x.ndim == 2 and grid.dtype in (np.float32, np.uint8):
        mx = np.ascontiguousarray(x / d, dtype=np.float32)
        my = np.ascontiguousarray(y / d, dtype=np.float32)
        out = cv2.remap(grid, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        return out.astype(np.float32) if grid.dtype == np.uint8 else out
    ny, nx = grid.shape[:2]
    fx = np.clip(x * np.float32(1 / d), 0, nx - 1.001)
    fy = np.clip(y * np.float32(1 / d), 0, ny - 1.001)
    x0, y0 = fx.astype(np.int32), fy.astype(np.int32)
    ax, ay = fx - x0, fy - y0
    if grid.ndim == 3:
        ax, ay = ax[..., None], ay[..., None]
    g00, g01 = grid[y0, x0], grid[y0, x0 + 1]
    g10, g11 = grid[y0 + 1, x0], grid[y0 + 1, x0 + 1]
    return (g00 * (1 - ax) + g01 * ax) * (1 - ay) + (g10 * (1 - ax) + g11 * ax) * ay


def shading(dem):
    """Lambert shading by the sun, times a cast-shadow mask (cached with the site)."""
    f = CACHE / "shade.npy"
    if f.exists():
        return np.load(f)
    gy, gx = np.gradient(dem, DZ)
    n = np.stack([-gx, -gy, np.ones_like(dem)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    s = np.array([math.cos(SUN_EL) * math.sin(SUN_AZ), math.cos(SUN_EL) * math.cos(SUN_AZ),
                  math.sin(SUN_EL)], np.float32)
    lam = np.clip(n @ s, 0, 1)
    ny, nx = dem.shape
    X, Y = np.meshgrid(np.arange(nx) * DZ, np.arange(ny) * DZ)
    lit = np.ones_like(dem, bool)
    for k in range(1, 121):                            # 0.15 m steps towards the sun
        L = 0.15 * k
        h = bilinear(dem, DZ, X + L * math.sin(SUN_AZ), Y + L * math.cos(SUN_AZ))
        lit &= h < dem + L * math.tan(SUN_EL)
    out = (0.38 + 0.62 * lam * lit).astype(np.float32)
    np.save(f, out)
    return out


def camera_R(heading_deg, roll=0.0, pitch=0.0, yaw_err=0.0):
    """World-to-camera rotation for a nadir camera whose image top points along heading
    (0 = east, 90 = north), with small roll, pitch and yaw errors (degrees)."""
    h = math.radians(heading_deg + yaw_err)
    fwd = np.array([math.cos(h), math.sin(h), 0.0])
    right = np.array([math.sin(h), -math.cos(h), 0.0])
    R0 = np.array([right, -fwd, [0.0, 0.0, -1.0]])     # rows: camera x, y, z in world
    r, p = math.radians(roll), math.radians(pitch)
    Rx = np.array([[1, 0, 0], [0, math.cos(p), -math.sin(p)], [0, math.sin(p), math.cos(p)]])
    Ry = np.array([[math.cos(r), 0, math.sin(r)], [0, 1, 0], [-math.sin(r), 0, math.cos(r)]])
    return Ry @ Rx @ R0


def render(R, C, K, size, dem, tex, shade, rng, steps=44):
    """Photograph the site: R world-to-camera, C centre, K intrinsics, size (w, h)."""
    w, h = size
    u, v = np.meshgrid(np.arange(w, dtype=np.float32) + 0.5,
                       np.arange(h, dtype=np.float32) + 0.5)
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    d = rays @ R.astype(np.float32)                    # = (R^T ray) for every pixel
    C = np.asarray(C, np.float32)
    zmax, zmin = float(dem.max()) + 0.2, float(dem.min()) - 0.2
    t0 = (C[2] - zmax) / -d[..., 2]
    t1 = (C[2] - zmin) / -d[..., 2]
    dt = (t1 - t0) / steps
    t_hit = t1.copy()
    done = np.zeros(t0.shape, bool)
    f_prev = None
    for k in range(steps + 1):
        t = t0 + k * dt
        x, y, z = C[0] + t * d[..., 0], C[1] + t * d[..., 1], C[2] + t * d[..., 2]
        f = z - bilinear(dem, DZ, x, y)
        if f_prev is not None:
            new = (~done) & (f <= 0)
            frac = f_prev / np.maximum(f_prev - f, 1e-6)
            t_hit = np.where(new, t - dt + frac * dt, t_hit)
            done |= new
        f_prev = f
    x, y = C[0] + t_hit * d[..., 0], C[1] + t_hit * d[..., 1]
    col = bilinear(tex, DT, x, y) * bilinear(shade, DZ, x, y)[..., None]
    r2 = ((u - w / 2) ** 2 + (v - h / 2) ** 2) / (w * w / 4)
    col *= (1 - 0.12 * r2)[..., None]                  # lens vignetting
    col += rng.normal(0, 1.6, col.shape)               # sensor noise (DN)
    return np.clip(col, 0, 255).astype(np.uint8)


def stock_volume_true(g=None):
    """The stockpile's volume above the bare ground: a cone, pi r^2 h / 3."""
    return math.pi * STOCK["r"] ** 2 * STOCK["h"] / 3
