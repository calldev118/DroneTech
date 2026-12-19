"""A drone's thermal camera over a solar plant, with labelled faults (Ch 33).

The camera (ASSUMED: a size common on drone thermal cameras)
    Uncooled microbolometer, 640 x 512 pixels of 12 um, 13 mm lens:
        f = 13 mm / 12 um = 1083.3 px,  HFOV 32.9 deg,  VFOV 26.6 deg,
        GSD = h / f = 2.77 cm at 30 m.
    It reports temperature (a radiometric camera). The labs store and use it as
    8 bits over a fixed span of 20 to 80 deg C, 0.235 deg C per grey level.
    Effects, all ASSUMED: optics blur 0.6 px; the detector's thermal time
    constant (TAU, 10 ms) smears the picture along the motion; the centre reads
    1 deg C warmer than the corners; fixed column offsets of 0.05 deg C; noise of
    0.05 deg C (NETD 50 mK).

The plant (sizes and temperatures ASSUMED, typical of a fixed-tilt plant)
    Modules 2.278 m x 1.134 m with 6 x 24 half-cells and three bypass-diode
    substrings, each two cell columns wide and the module's full length. Tables
    tilt 25 deg towards the south and are drawn flat on the ground at their
    projected size. Style "A": two modules up the slope in portrait (2P), sand
    between the rows. Style "B": four modules in landscape (4L), grass between
    the rows: the "new site" of Lab 33.4.
    Faults (labelled): class 0 "hot cell", one half-cell 4 to 30 deg C hotter;
    class 1 "substring", a third of a module 3 to 8 deg C hotter. Faults are
    about ten times commoner than in a real plant, so every picture has some.
    Look-alikes (not labelled): warm dust along a module's lower edge, hot
    inverter boxes on the ground, and sun glare on the glass, which moves with
    the drone because it is a reflection.

Frames as in Chapter 32: NED world (ground at d = 0), FRD body, OpenCV camera
looking straight down with the top of the picture towards the nose.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ch32"))
from camera import cam_pose, rot_nb  # noqa: E402,F401  (Chapter 32's frames)

cv2.setNumThreads(2)                          # keep the shared server light

PIX_M, F_M = 12e-6, 13e-3                     # pixel pitch, focal length (ASSUMED)
W, H = 640, 512
F = F_M / PIX_M                               # 1083.3 px
K = np.array([[F, 0, (W - 1) / 2], [0, F, (H - 1) / 2], [0, 0, 1.0]])
HFOV = math.degrees(2 * math.atan(W / 2 / F))
VFOV = math.degrees(2 * math.atan(H / 2 / F))
LO, HI = 20.0, 80.0                           # fixed span of the 8-bit picture
TAU = 0.010                                   # bolometer time constant, s
CLASSES = ("hot cell", "substring")

RES = 0.02                                    # plant map, metres per pixel
MOD_L, MOD_S, GAP = 2.278, 1.134, 0.02        # module long and short side, gap
TILT = math.radians(25)
STYLES = {
    #     modules up the slope, along the row, portrait?, row pitch, ground
    "A": dict(up=2, along=26, portrait=True, pitch=9.0, ground="sand"),
    "B": dict(up=4, along=12, portrait=False, pitch=8.0, ground="grass"),
}


def to_u8(T):
    """Temperature (deg C) to the 8-bit picture over the fixed span."""
    return np.clip((T - LO) / (HI - LO) * 255 + 0.5, 0, 255).astype(np.uint8)


def to_temp(u8):
    return LO + u8.astype(np.float32) * (HI - LO) / 255


def field(shape, scales_px, amps, rng):
    """Smooth random texture: a sum of noise layers, one per scale (pixels)."""
    out = np.zeros(shape, np.float32)
    for s, a in zip(scales_px, amps):
        small = rng.normal(0, 1, (max(2, int(shape[0] / s)), max(2, int(shape[1] / s))))
        out += a * cv2.resize(small.astype(np.float32), (shape[1], shape[0]),
                              interpolation=cv2.INTER_CUBIC)
    return out


class Plant:
    """One solar plant: a temperature map (deg C, RES m per pixel, centre at 0, 0
    NED, rows southwards) and the list of its faults with their ground corners."""

    def __init__(self, seed, style="A", rows=None, tables=2):
        rng = np.random.default_rng(seed)
        st = STYLES[style]
        self.style, self.seed = style, seed
        rows = rows or int(rng.integers(3, 6))
        # one module's footprint, north-south (projected) and east-west
        if st["portrait"]:
            mn, me, nu, nv = MOD_L * math.cos(TILT), MOD_S, 6, 24
        else:
            mn, me, nu, nv = MOD_S * math.cos(TILT), MOD_L, 24, 6
        tn = st["up"] * (mn + GAP) - GAP              # table, north-south
        te = st["along"] * (me + GAP) - GAP           # table, east-west
        span_e = tables * te + (tables - 1) * 1.0
        span_n = (rows - 1) * st["pitch"] + tn
        margin = 6.0
        self.size_n, self.size_e = span_n + 2 * margin, span_e + 2 * margin
        hpx, wpx = round(self.size_n / RES), round(self.size_e / RES)
        self.n0, self.e0 = self.size_n / 2, -self.size_e / 2

        # ground: temperature, texture, shadows and inverter boxes
        sand = st["ground"] == "sand"
        tg = rng.uniform(50, 60) if sand else rng.uniform(34, 40)
        T = tg + field((hpx, wpx), (5, 25, 125), (0.6, 1.0, 1.5) if sand
                       else (1.2, 0.8, 1.0), rng)
        self.ground_temp = tg
        self.tmod = rng.uniform(45, 55) if sand else rng.uniform(40, 50)
        shade = rng.uniform(7, 13) if sand else rng.uniform(3, 6)
        mask = np.zeros((hpx, wpx), np.uint8)
        self.faults, self.tables = [], []
        mpx_n, mpx_e = round(mn / RES), round(me / RES)
        tpl = self._template(mpx_n, mpx_e, nu, nv, st["portrait"])
        for r in range(rows):
            n_top = span_n / 2 - r * st["pitch"]
            for t in range(tables):
                e_left = -span_e / 2 + t * (te + 1.0)
                self.tables.append((n_top, e_left, tn, te))
                # shadow on the ground north of the table (sun in the south)
                w_sh = rng.uniform(1.0, 2.5)
                r0 = self.row(n_top + w_sh)
                r1 = self.row(n_top)
                c0, c1 = self.col(e_left), self.col(e_left + te)
                ramp = np.linspace(0.3, 1.0, max(1, r1 - r0))[:, None]
                T[r0:r1, c0:c1] -= shade * ramp
                for i in range(st["up"]):
                    for j in range(st["along"]):
                        mt = n_top - i * (mn + GAP)
                        ml = e_left + j * (me + GAP)
                        self._module(T, mask, tpl, mt, ml, mn, me, nu, nv,
                                     st["portrait"], rng)
        # inverter boxes between rows: hot, but on the ground
        for _ in range(int(rng.integers(1, 4))):
            r = int(rng.integers(0, rows - 1)) if rows > 1 else 0
            n_c = span_n / 2 - r * st["pitch"] - tn - (st["pitch"] - tn) / 2
            e_c = rng.uniform(-span_e / 2 + 2, span_e / 2 - 2)
            rr, cc = self.row(n_c + 0.6), self.col(e_c - 1.2)
            T[rr:rr + round(1.2 / RES), cc:cc + round(2.4 / RES)] = (
                tg + rng.uniform(12, 25))
        self.T = cv2.GaussianBlur(T, (0, 0), 0.7)    # heat spreads a little
        self.mask = mask
        self.sun = (math.radians(rng.uniform(30, 70)),   # elevation
                    math.radians(rng.uniform(140, 220)))  # azimuth from north

    def row(self, n):
        return int(round((self.n0 - n) / RES))

    def col(self, e):
        return int(round((e - self.e0) / RES))

    @staticmethod
    def _template(hp, wp, nu, nv, portrait):
        """A healthy module's pattern: cooler frame and cell edges, warmer top."""
        t = np.zeros((hp, wp), np.float32)
        for k in range(1, nu):
            t[:, round(k * wp / nu)] -= 0.4
        for k in range(1, nv):
            t[round(k * hp / nv), :] -= 0.4
        t += np.linspace(1.0, 0.0, hp, dtype=np.float32)[:, None]
        t[:2, :] = t[-2:, :] = -3.0
        t[:, :2] = t[:, -2:] = -3.0
        return t

    def _module(self, T, mask, tpl, top, left, mn, me, nu, nv, portrait, rng):
        r0, c0 = self.row(top), self.col(left)
        hp, wp = tpl.shape
        cells = rng.normal(0, 0.25, (nv, nu)).astype(np.float32)
        m = (self.tmod + rng.normal(0, 0.7) + tpl
             + cv2.resize(cells, (wp, hp), interpolation=cv2.INTER_NEAREST))
        if rng.random() < 0.2:                       # dust along the lower edge
            b = int(rng.integers(3, 6))
            m[-b - 2:-2, 2:-2] += rng.uniform(1, 3)
        cn, ce = mn / nv, me / nu                    # one cell, metres
        if rng.random() < 0.10:                      # hot cell
            iu, iv = int(rng.integers(nu)), int(rng.integers(nv))
            dT = float(np.exp(rng.uniform(math.log(4), math.log(30))))
            a0, a1 = round(iv * hp / nv), round((iv + 1) * hp / nv)
            b0, b1 = round(iu * wp / nu), round((iu + 1) * wp / nu)
            m[a0:a1, b0:b1] += dT
            if rng.random() < 0.5:                   # a hotter point inside
                pa = int(rng.integers(a0, a1))
                pb = int(rng.integers(b0, b1))
                m[max(pa - 1, a0):pa + 2, max(pb - 1, b0):pb + 2] += 0.5 * dT
            self._fault(0, top - iv * cn, left + iu * ce, cn, ce, dT)
        if rng.random() < 0.025:                     # substring (bypass diode)
            k = int(rng.integers(3))
            dT = float(rng.uniform(3, 8))
            if portrait:                             # two cell columns
                b0, b1 = round(2 * k * wp / nu), round((2 * k + 2) * wp / nu)
                m[2:-2, max(b0, 2):min(b1, wp - 2)] += dT
                self._fault(1, top, left + 2 * k * ce, mn, 2 * ce, dT)
            else:                                    # two cell lines
                a0, a1 = round(2 * k * hp / nv), round((2 * k + 2) * hp / nv)
                m[max(a0, 2):min(a1, hp - 2), 2:-2] += dT
                self._fault(1, top - 2 * k * cn, left, 2 * cn, me, dT)
        T[r0:r0 + hp, c0:c0 + wp] = m
        mask[r0:r0 + hp, c0:c0 + wp] = 1

    def _fault(self, cls, top, left, dn, de, dT):
        corners = np.array([[top, left, 0], [top, left + de, 0],
                            [top - dn, left + de, 0], [top - dn, left, 0]])
        self.faults.append(dict(cls=cls, corners=corners, dT=round(dT, 2),
                                centre=corners[:, :2].mean(0)))

    def homography(self, C, R_cn):
        """Plant map pixels to camera pixels (Chapter 32's plane homography)."""
        A = np.array([[0.0, -RES, self.n0 - 0.5 * RES],
                      [RES, 0, self.e0 + 0.5 * RES], [0, 0, 1]])
        M = np.column_stack([R_cn[:, 0], R_cn[:, 1], -R_cn @ C])
        return K @ M @ A

    def on_module(self, n, e):
        r, c = self.row(n), self.col(e)
        return 0 <= r < self.mask.shape[0] and 0 <= c < self.mask.shape[1] and \
            self.mask[r, c] > 0


def project(C, R_cn, pts):
    p = (np.asarray(pts, float) - C) @ R_cn.T
    return (K[:2, :2] @ (p[:, :2] / p[:, 2:3]).T + K[:2, 2:3]).T


def glare_point(plant, C):
    """Where on the ground the camera at C sees the sun reflected by a module."""
    el, az = plant.sun
    s = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az),
                  -math.sin(el)])                       # towards the sun, NED
    n = np.array([-math.sin(TILT), 0.0, -math.cos(TILT)])  # module normal
    r = 2 * (s @ n) * n - s                             # reflected ray
    if r[2] >= -1e-3:
        return None
    return C - (C[2] / r[2]) * r


FPN = np.random.default_rng(7).normal(0, 0.05, W).astype(np.float32)
YY, XX = np.mgrid[0:H, 0:W].astype(np.float32)
VIGN = 1.0 - (((XX - W / 2) ** 2 + (YY - H / 2) ** 2) / ((W / 2) ** 2 + (H / 2) ** 2))


def render(plant, pos, R_nb, rng, vel=(0.0, 0.0, 0.0), glare=True):
    """Thermal picture (deg C, float32) seen from `pos` (NED) with attitude R_nb,
    its labels (dicts with cls, box x0 y0 x1 y1 in px, vis = visible share, dT,
    id = the fault's index in plant.faults)
    and an info dict (gsd, glare = its pixel position or None)."""
    C, R_cn = cam_pose(pos, R_nb)
    Hm = plant.homography(C, R_cn)
    info = dict(gsd=float(-C[2] / F), glare=None)
    T = cv2.warpPerspective(plant.T, Hm, (W, H), flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_CONSTANT,
                            borderValue=float(plant.ground_temp))
    if glare:
        g = glare_point(plant, C)
        if g is not None and plant.on_module(g[0], g[1]):
            u, v = project(C, R_cn, g[None])[0]
            if -40 < u < W + 40 and -40 < v < H + 40:
                gsd = -C[2] / F
                sig = rng.uniform(0.3, 0.6) / gsd
                amp = rng.uniform(6, 15)
                T += amp * np.exp(-((XX - u) ** 2 + (YY - v) ** 2) / (2 * sig ** 2))
                info["glare"] = (float(u), float(v))
    T = cv2.GaussianBlur(T, (0, 0), 0.6)
    # smear along the motion: the bolometer remembers the last ~TAU seconds
    v_c = R_cn @ np.asarray(vel, float) * F / -C[2] * TAU     # px per TAU
    L = math.hypot(v_c[0], v_c[1])
    if L > 0.3:
        n = int(math.ceil(3 * L)) + 1
        k = np.zeros((2 * n + 1, 2 * n + 1), np.float32)
        for i in range(n):
            w = math.exp(-i / L)
            x, y = n - v_c[0] * i / L, n - v_c[1] * i / L
            k[int(round(y)), int(round(x))] += w
        T = cv2.filter2D(T, -1, k / k.sum())
    T = T + 1.0 * VIGN - 0.5 + FPN[None, :]
    T = T + rng.normal(0, 0.05, T.shape).astype(np.float32)
    labels = []
    for fid, f in enumerate(plant.faults):
        uv = project(C, R_cn, f["corners"])
        x0, y0 = uv.min(0)
        x1, y1 = uv.max(0)
        area = (x1 - x0) * (y1 - y0)
        cx0, cy0, cx1, cy1 = max(x0, 0), max(y0, 0), min(x1, W), min(y1, H)
        if cx1 <= cx0 or cy1 <= cy0:
            continue
        vis = (cx1 - cx0) * (cy1 - cy0) / area
        labels.append(dict(cls=f["cls"], box=[float(cx0), float(cy0), float(cx1),
                                              float(cy1)], vis=round(float(vis), 3),
                           dT=f["dT"], id=fid))
    return T.astype(np.float32), labels, info


def pixel_to_ground(C, R_cn, u, v):
    """Where the ray through pixel (u, v) meets the ground (d = 0), NED."""
    r = R_cn.T @ np.array([(u - K[0, 2]) / F, (v - K[1, 2]) / F, 1.0])
    return C + (-C[2] / r[2]) * r


def random_view(plant, rng, h=(20.0, 35.0), speed=5.0):
    """A random survey-like pose over the plant: position, attitude, velocity."""
    n = rng.uniform(-plant.size_n / 2 + 8, plant.size_n / 2 - 8)
    e = rng.uniform(-plant.size_e / 2 + 8, plant.size_e / 2 - 8)
    hh = rng.uniform(*h)
    yaw = math.radians(90 * int(rng.integers(4)) + rng.normal(0, 5))
    R = rot_nb(math.radians(rng.normal(0, 2)), math.radians(rng.normal(0, 2)), yaw)
    vel = speed * np.array([math.cos(yaw), math.sin(yaw), 0.0])
    return np.array([n, e, -hh]), R, vel
