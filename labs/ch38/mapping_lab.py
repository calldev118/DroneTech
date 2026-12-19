"""Lab 38.2: map a village end to end, from flight plan to orthomosaic, and check the map.

Run:  tools/sitl/venv/bin/python labs/ch38/mapping_lab.py        (about 15 min the first
      time: the 176 photos are rendered once into tools/cache/ch38; then about 5 min)

1. Plan: RD-2 at 60 m with a 960 x 720 camera (f = 1,200 px: GSD 5 cm, the SVAMITVA
   figure), 80 % forward and 70 % side overlap, eight lines over the 140 m x 100 m site.
   Each photo is taken from a slightly wrong place and attitude, as in real flight.
2. Photos: village.py renders every photo (perspective, sun, shadows, sensor noise).
3. Structure from motion, the way OpenDroneMap and every photogrammetry program does it:
   SIFT features, matching between overlapping photos with a ratio test and a RANSAC
   fundamental matrix, tracks of the same point across photos, triangulation, then a
   bundle adjustment that moves every camera and every point until the reprojection
   errors (and the GNSS and GCP misfits, weighted by their accuracy) are smallest.
4. Four ways to fix the map to the Earth: standalone GNSS; GNSS + five GCPs; GNSS + two
   GCPs on one edge; RTK positions and no GCPs. Five check points, never used in the
   adjustment, measure the accuracy, as a surveyor would.
5. Products: a DSM (0.5 m grid) from the points, an orthomosaic (5 cm) and the volume of
   the gravel stockpile, each compared with the truth.
Writes results/mapping.json and results/mapping.npz (Worked examples 38.4, 38.5, 38.17; Figures 38.4 to 38.7).
"""

import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy.sparse import coo_matrix
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import village as V  # noqa: E402

OUT = HERE / "results"
PHOTOS = V.CACHE / "photos"
cv2.setNumThreads(2)
W_IMG, H_IMG, F_PX = 960, 720, 1200.0
K = np.array([[F_PX, 0, W_IMG / 2], [0, F_PX, H_IMG / 2], [0, 0, 1.0]])
ALT, SPEED = 60.0, 6.0                                   # m above home, m/s
FWD, SIDE = 0.80, 0.70                                   # overlaps
GNSS_BIAS = np.array([1.2, -0.8, 2.4])                   # standalone receiver, ASSUMED
SIG_GNSS, SIG_RTK = (1.5, 3.0), (0.03, 0.05)             # (horizontal, vertical) m
SIG_PX, SIG_ATT, SIG_GCP = 0.7, math.radians(2.0), (0.01, 0.02)
FOCAL_ERR = 1.005                                        # lens calibration 0.5 % out


# ------------------------------------------------------------------ 1 plan
def plan(seed=7):
    """Flight lines along x (east), serpentine; true poses and what the drone records."""
    gsd = ALT / F_PX
    foot_x, foot_y = H_IMG * gsd, W_IMG * gsd           # image top points along the line
    dx, dy = (1 - FWD) * foot_x, (1 - SIDE) * foot_y
    rng = np.random.default_rng(seed)
    shots = []
    ys = np.arange(2.0, V.H_SITE + dy / 2, dy)
    for k, y in enumerate(ys):
        xs = np.arange(-8.0, V.W_SITE + 8.0 + 1e-6, dx)
        heading = 0.0 if k % 2 == 0 else 180.0
        for x in (xs if k % 2 == 0 else xs[::-1]):
            c = np.array([x + rng.normal(0, 0.3), y + rng.normal(0, 0.5),
                          ALT + rng.normal(0, 0.3)])
            att = (rng.normal(0, 1.5), rng.normal(0, 1.5), rng.normal(0, 2.0))
            R = V.camera_R(heading, *att)
            imu = V.camera_R(heading, att[0] + rng.normal(0, 0.5), att[1] + rng.normal(0, 0.5),
                             att[2] + rng.normal(0, 2.0))
            gnss = c + GNSS_BIAS + rng.normal(0, 1, 3) * np.array([0.5, 0.5, 1.0])
            rtk = c + rng.normal(0, 1, 3) * np.array([0.02, 0.02, 0.03])
            shots.append(dict(line=k, C=c, R=R, imu=imu, gnss=gnss, rtk=rtk))
    return shots, dict(gsd=gsd, foot=(foot_x, foot_y), dx=dx, dy=dy, lines=len(ys))


def photos(shots):
    PHOTOS.mkdir(parents=True, exist_ok=True)
    need = [i for i in range(len(shots)) if not (PHOTOS / f"IMG_{i:04d}.jpg").exists()]
    if need:
        dem, _g, tex = V.build()
        shade = V.shading(dem)
        for i in need:
            s = shots[i]
            img = V.render(s["R"], s["C"], K, (W_IMG, H_IMG), dem, tex, shade,
                           np.random.default_rng(1000 + i))
            Image.fromarray(img).save(PHOTOS / f"IMG_{i:04d}.jpg", quality=93)
    return [PHOTOS / f"IMG_{i:04d}.jpg" for i in range(len(shots))]


# ------------------------------------------------------------------ 2 features, matches
def features(files, n=2500):
    sift = cv2.SIFT_create(nfeatures=n, contrastThreshold=0.015)
    out = []
    for f in files:
        g = cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2GRAY)
        kp, des = sift.detectAndCompute(g, None)
        out.append((np.array([k.pt for k in kp], np.float32), des))
    return out


def match(feats, shots, radius=40.0, ratio=0.75):
    """Pairs whose recorded centres are within radius; ratio test; RANSAC F (1 px)."""
    bf = cv2.BFMatcher(cv2.NORM_L2)
    pairs, stats = {}, []
    cen = np.array([s["gnss"] for s in shots])
    for i in range(len(shots)):
        for j in range(i + 1, len(shots)):
            if np.hypot(*(cen[i, :2] - cen[j, :2])) > radius:
                continue
            (p1, d1), (p2, d2) = feats[i], feats[j]
            knn = bf.knnMatch(d1, d2, k=2)
            good = [m for m, n2 in (k for k in knn if len(k) == 2)
                    if m.distance < ratio * n2.distance]
            if len(good) < 30:
                continue
            a = np.array([[m.queryIdx, m.trainIdx] for m in good])
            try:
                F, inl = cv2.findFundamentalMat(p1[a[:, 0]], p2[a[:, 1]], cv2.USAC_MAGSAC,
                                                1.0, 0.999, 5000)
            except cv2.error:                            # no model found
                F = None
            if F is None or F.shape != (3, 3):
                continue
            keep = a[inl.ravel() == 1]
            stats.append((i, j, len(good), len(keep)))
            if len(keep) >= 20:
                pairs[(i, j)] = keep
    return pairs, stats


def tracks(feats, pairs, min_views=3):
    """Union-find over (image, keypoint): one track per physical point."""
    off = np.cumsum([0] + [len(f[0]) for f in feats])
    parent = np.arange(off[-1])

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for (i, j), m in pairs.items():
        for qa, qb in m:
            ra, rb = find(off[i] + qa), find(off[j] + qb)
            if ra != rb:
                parent[rb] = ra
    groups = {}
    img_of = np.searchsorted(off, np.arange(off[-1]), side="right") - 1
    for g in range(off[-1]):
        groups.setdefault(find(g), []).append(g)
    obs_cam, obs_pt, obs_uv = [], [], []
    n = 0
    for members in groups.values():
        cams = img_of[members]
        if len(members) < min_views or len(set(cams)) != len(cams):
            continue                                     # too short, or self-contradictory
        for g, c in zip(members, cams):
            obs_cam.append(c)
            obs_pt.append(n)
            obs_uv.append(feats[c][0][g - off[c]])
        n += 1
    return np.array(obs_cam), np.array(obs_pt), np.array(obs_uv, float), n


# ------------------------------------------------------------------ 3 geometry
def rodrigues(w):
    """Rotation matrices for rotation vectors w (n, 3)."""
    th = np.linalg.norm(w, axis=1)[:, None, None]
    k = w / np.maximum(th[:, :, 0], 1e-12)
    Kx = np.zeros((len(w), 3, 3))
    Kx[:, 0, 1], Kx[:, 0, 2], Kx[:, 1, 2] = -k[:, 2], k[:, 1], -k[:, 0]
    Kx[:, 1, 0], Kx[:, 2, 0], Kx[:, 2, 1] = k[:, 2], -k[:, 1], k[:, 0]
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def project(R, C, X):
    p = np.einsum("nij,nj->ni", R, X - C)
    return np.stack([F_PX * p[:, 0] / p[:, 2] + K[0, 2], F_PX * p[:, 1] / p[:, 2] + K[1, 2]], 1)


def triangulate(Rs, Cs, uv):
    """Linear (DLT) triangulation of one point seen by several cameras."""
    A = []
    for R, C, (u, v) in zip(Rs, Cs, uv):
        P = K @ np.hstack([R, -R @ C[:, None]])
        A += [u * P[2] - P[0], v * P[2] - P[1]]
    X = np.linalg.svd(np.array(A))[2][-1]
    return X[:3] / X[3]


def tri_all(R, C, cam, pt, uv, npts):
    order = np.argsort(pt, kind="stable")
    cuts = np.flatnonzero(np.diff(pt[order])) + 1
    return np.array([triangulate(R[cam[g]], C[cam[g]], uv[g]) for g in np.split(order, cuts)])


def subset(cam, pt, npts, n=8000, seed=3):
    """The tie points the adjustment uses: n tracks seen in at least four photos. The rest
    are triangulated afterwards from the adjusted cameras, as real programs do."""
    views = np.bincount(pt, minlength=npts)
    ok = np.flatnonzero(views >= 4)
    pick = np.sort(np.random.default_rng(seed).choice(ok, min(n, len(ok)), replace=False))
    new = -np.ones(npts, int)
    new[pick] = np.arange(len(pick))
    m = new[pt] >= 0
    return m, new[pt[m]], len(pick)


def prefilter(R, C, cam, pt, uv, npts, max_px=80.0):
    """First guess of every tie point from the recorded poses; drop tracks that make no
    sense even then (a wrong match triangulates kilometres away)."""
    X0 = tri_all(R, C, cam, pt, uv, npts)
    e0 = np.linalg.norm(project(R[cam], C[cam], X0[pt]) - uv, axis=1)
    worst = np.zeros(npts)
    np.maximum.at(worst, pt, e0)
    good = (worst < max_px) & (X0[:, 2] > -20) & (X0[:, 2] < 40)
    new = -np.ones(npts, int)
    new[good] = np.arange(good.sum())
    k = new[pt] >= 0
    return cam[k], new[pt[k]], uv[k], X0[good]


def densify(R, C, cam, pt, uv, npts, max_err=1.5):
    """Triangulate every track from the adjusted cameras; keep those that reproject well."""
    X = tri_all(R, C, cam, pt, uv, npts)
    e = np.linalg.norm(project(R[cam], C[cam], X[pt]) - uv, axis=1)
    worst = np.zeros(npts)
    np.maximum.at(worst, pt, e)
    return X[worst < max_err], float(np.mean(worst < max_err))


def _jacobians(R, C, X, cam, pt):
    """p = R (X - C); image point (u, v) = f (px, py) / pz + centre. Returns the projection,
    the 2 x 6 blocks for each camera's (w, C) and the 2 x 3 blocks for each point."""
    Rc = R[cam]
    p = np.einsum("nij,nj->ni", Rc, X[pt] - C[cam])
    iz = 1 / p[:, 2]
    z = np.zeros(len(p))
    dp = F_PX * np.stack([np.stack([iz, z, -p[:, 0] * iz * iz], 1),
                          np.stack([z, iz, -p[:, 1] * iz * iz], 1)], 1)      # (n, 2, 3)
    skew = np.zeros((len(p), 3, 3))
    skew[:, 0, 1], skew[:, 0, 2], skew[:, 1, 2] = -p[:, 2], p[:, 1], -p[:, 0]
    skew[:, 1, 0], skew[:, 2, 0], skew[:, 2, 1] = p[:, 2], -p[:, 1], p[:, 0]
    A = np.concatenate([dp @ -skew, dp @ -Rc], 2)                            # (n, 2, 6)
    B = dp @ Rc                                                              # (n, 2, 3)
    uv = F_PX * p[:, :2] * iz[:, None] + K[:2, 2]
    return uv, A, B


def bundle(R0, C_rec, sig_c, cam, pt, uv, X0, gcp=None, loss="huber", nfev=30):
    """Bundle adjustment by Levenberg-Marquardt with the Schur complement, as photogrammetry
    programs do it. Unknowns: a small rotation w on top of each camera's IMU attitude R0,
    each camera centre C and each point X. Residuals (in standard deviations): image
    misfit / SIG_PX; (C - recorded C) / sig_c; w / SIG_ATT; for GCPs (X - surveyed) / SIG_GCP.
    Huber loss (k = 3) by reweighting. Each step solves only for the cameras (6 per camera)
    after eliminating the points, which is why thousands of points cost little."""
    nc, npt, no = len(R0), len(X0), len(cam)
    sc = np.array([sig_c[0], sig_c[0], sig_c[1]])
    sg = np.array([SIG_GCP[0], SIG_GCP[0], SIG_GCP[1]])
    pc = np.r_[np.full(3, 1 / SIG_ATT ** 2), 1 / sc ** 2]                  # camera prior
    gi = gcp[0] if gcp is not None else np.zeros(0, int)
    # pairs of observations of the same point: they couple two cameras in the Schur matrix
    order = np.argsort(pt, kind="stable")
    counts = np.bincount(pt, minlength=npt)
    starts = np.r_[0, np.cumsum(counts)[:-1]]
    pa, pb = [], []
    for v in np.unique(counts[counts > 0]):
        ps = np.flatnonzero(counts == v)
        idx = order[starts[ps][:, None] + np.arange(v)]                      # (n_v, v)
        pa.append(np.repeat(idx, v, axis=1).ravel())
        pb.append(np.tile(idx, (1, v)).ravel())
    pa, pb = np.concatenate(pa), np.concatenate(pb)
    k6 = np.arange(6)
    rr = (6 * cam[pa])[:, None, None] + k6[None, :, None]
    cc = (6 * cam[pb])[:, None, None] + k6[None, None, :]
    rr, cc = np.broadcast_to(rr, (len(pa), 6, 6)).ravel(), np.broadcast_to(cc, (len(pa), 6, 6)).ravel()

    def cost(w, C, X):
        R = rodrigues(w) @ R0
        r = (project(R[cam], C[cam], X[pt]) - uv) / SIG_PX
        s = np.linalg.norm(r, axis=1)
        rho = np.where(s <= 3, s * s, 2 * 3 * s - 9) if loss == "huber" else s * s
        c = rho.sum() + np.sum(((C - C_rec) / sc) ** 2) + np.sum((w / SIG_ATT) ** 2)
        if gcp is not None:
            c += np.sum(((X[gi] - gcp[1]) / sg) ** 2)
        return c

    w, C, X = np.zeros((nc, 3)), C_rec.copy(), X0.copy()
    lam, cur, it = 1e-3, cost(w, C, X), 0
    for it in range(1, nfev + 1):
        R = rodrigues(w) @ R0
        proj, A, B = _jacobians(R, C, X, cam, pt)
        r = (proj - uv) / SIG_PX
        A, B = A / SIG_PX, B / SIG_PX
        s = np.linalg.norm(r, axis=1)
        wt = np.where(s <= 3, 1.0, 3 / np.maximum(s, 1e-9)) if loss == "huber" else np.ones(no)
        At, Bt = A * wt[:, None, None], B * wt[:, None, None]
        U = np.zeros((nc, 6, 6))
        np.add.at(U, cam, np.einsum("nki,nkj->nij", At, A))
        U += np.diag(pc)
        V = np.zeros((npt, 3, 3))
        np.add.at(V, pt, np.einsum("nki,nkj->nij", Bt, B))
        V[gi] += np.diag(1 / sg ** 2)
        V[counts == 0] = np.eye(3)                       # points no longer observed: frozen
        Wo = np.einsum("nki,nkj->nij", At, B)                               # (no, 6, 3)
        gc = np.zeros((nc, 6))
        np.add.at(gc, cam, np.einsum("nki,nk->ni", At, r))
        gc += np.c_[w / SIG_ATT ** 2, (C - C_rec) / sc ** 2]
        gp = np.zeros((npt, 3))
        np.add.at(gp, pt, np.einsum("nki,nk->ni", Bt, r))
        if gcp is not None:
            gp[gi] += (X[gi] - gcp[1]) / sg ** 2
        while True:
            Ud = U + lam * np.einsum("nii->ni", U)[:, :, None] * np.eye(6)
            Vd = V + lam * np.einsum("nii->ni", V)[:, :, None] * np.eye(3)
            Vi = np.linalg.inv(Vd)
            Y = Wo @ Vi[pt]                                                  # (no, 6, 3)
            S = np.zeros((6 * nc, 6 * nc))
            S[np.repeat(6 * np.arange(nc), 36) + np.tile(np.repeat(k6, 6), nc),
              np.repeat(6 * np.arange(nc), 36) + np.tile(np.tile(k6, 6), nc)] = Ud.ravel()
            blk = np.einsum("nij,nkj->nik", Y[pa], Wo[pb]).ravel()
            S -= coo_matrix((blk, (rr, cc)), shape=S.shape).toarray()
            b = -gc.ravel() + np.bincount(
                (6 * cam[:, None] + k6).ravel(),
                np.einsum("nij,nj->ni", Y, gp[pt]).ravel(), minlength=6 * nc)
            dc = np.linalg.solve(S, b).reshape(nc, 6)
            tmp = np.zeros((npt, 3))
            np.add.at(tmp, pt, np.einsum("nij,ni->nj", Wo, dc[cam]))
            dx = np.einsum("nij,nj->ni", Vi, -gp - tmp)
            w2, C2, X2 = w + dc[:, :3], C + dc[:, 3:], X + dx
            new = cost(w2, C2, X2)
            if new < cur:
                w, C, X, cur = w2, C2, X2, new
                lam = max(lam / 3, 1e-7)
                break
            lam *= 4
            if lam > 1e6:
                break
        if lam > 1e6 or np.abs(dc).max() < 1e-6:
            break
    R = rodrigues(w) @ R0
    e = np.linalg.norm(project(R[cam], C[cam], X[pt]) - uv, axis=1)
    return R, C, X, e, it


def marker_obs(shots, pts, rng, noise=0.3):
    """Where an operator clicks each marker in each photo (true projection + 0.3 px)."""
    obs = {}
    for name, (x, y) in pts.items():
        X = np.array([x, y, float(V.ground(x, y))])
        for i, s in enumerate(shots):
            u, v = project(s["R"][None], s["C"][None], X[None])[0]
            if 20 < u < W_IMG - 20 and 20 < v < H_IMG - 20:
                obs.setdefault(name, []).append((i, u + rng.normal(0, noise),
                                                 v + rng.normal(0, noise)))
    return obs


# ------------------------------------------------------------------ 4 products
def dsm_from_points(X, cell=0.5):
    from scipy.interpolate import griddata
    nx, ny = int(V.W_SITE / cell), int(V.H_SITE / cell)
    ix = np.floor(X[:, 0] / cell).astype(int)
    iy = np.floor(X[:, 1] / cell).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    grid = np.full((ny, nx), np.nan)
    key = iy[ok] * nx + ix[ok]
    order = np.argsort(key)
    k_s, z_s = key[order], X[ok, 2][order]
    starts = np.r_[0, np.flatnonzero(np.diff(k_s)) + 1]
    for a, b in zip(starts, np.r_[starts[1:], len(k_s)]):
        grid.flat[k_s[a]] = np.median(z_s[a:b])
    filled = np.isfinite(grid)
    gy, gx = np.mgrid[0:ny, 0:nx]
    dsm = griddata((gx[filled], gy[filled]), grid[filled], (gx, gy), method="linear")
    near = griddata((gx[filled], gy[filled]), grid[filled], (gx, gy), method="nearest")
    dsm = np.where(np.isfinite(dsm), dsm, near)
    return dsm, filled.mean()


def truth_dsm(dem, cell=0.5):
    n = int(round(cell / V.DZ))
    ny, nx = int(V.H_SITE / cell), int(V.W_SITE / cell)
    c = n // 2
    return dem[c:c + ny * n:n, c:c + nx * n:n][:ny, :nx]


def orthomosaic(R, C, dsm, files, cell=0.05, dsm_cell=0.5):
    nx, ny = int(V.W_SITE / cell), int(V.H_SITE / cell)
    X, Y = np.meshgrid((np.arange(nx) + 0.5) * cell, (np.arange(ny) + 0.5) * cell)
    Z = cv2.resize(dsm.astype(np.float32), (nx, ny), interpolation=cv2.INTER_LINEAR)
    owner = cKDTree(C[:, :2]).query(np.c_[X.ravel(), Y.ravel()])[1].reshape(ny, nx)
    out = np.zeros((ny, nx, 3), np.uint8)
    for i in np.unique(owner):
        m = owner == i
        yy, xx = np.nonzero(m)
        y0, y1, x0, x1 = yy.min(), yy.max() + 1, xx.min(), xx.max() + 1
        P = np.stack([X[y0:y1, x0:x1], Y[y0:y1, x0:x1], Z[y0:y1, x0:x1]], -1).reshape(-1, 3)
        uv = project(np.repeat(R[i][None], len(P), 0), np.repeat(C[i][None], len(P), 0), P)
        img = cv2.cvtColor(cv2.imread(str(files[i])), cv2.COLOR_BGR2RGB)
        mx = uv[:, 0].reshape(y1 - y0, x1 - x0).astype(np.float32)
        my = uv[:, 1].reshape(y1 - y0, x1 - x0).astype(np.float32)
        tile = cv2.remap(img, mx - 0.5, my - 0.5, cv2.INTER_LINEAR)
        sub = m[y0:y1, x0:x1]
        out[y0:y1, x0:x1][sub] = tile[sub]
    return out


def stock_volume(dsm, cell=0.5, r_in=10.0, r_out=12.5):
    """Volume above a plane fitted to a ring of ground round the pile."""
    s = V.STOCK
    ny, nx = dsm.shape
    X, Y = np.meshgrid((np.arange(nx) + 0.5) * cell, (np.arange(ny) + 0.5) * cell)
    r = np.hypot(X - s["x"], Y - s["y"])
    ring = (r > r_in) & (r < r_out)
    A = np.c_[X[ring], Y[ring], np.ones(ring.sum())]
    a, b, c = np.linalg.lstsq(A, dsm[ring], rcond=None)[0]
    inside = r <= r_in
    return float(np.sum(np.clip(dsm[inside] - (a * X[inside] + b * Y[inside] + c), 0, None))
                 * cell * cell)


def ground_filter(dsm, cell=0.5, window=14.0):
    """A simple DTM: the lowest surface under a window larger than any house or tree
    (grey opening), smoothed. Real programs use cloth or progressive filters (ODM's SMRF)."""
    from scipy import ndimage
    n = int(window / cell) | 1
    low = ndimage.grey_opening(dsm, size=(n, n))
    return ndimage.uniform_filter(low, size=9)


def tree_heights(chm, cell=0.5):
    """Height of each tree from the canopy height model (its highest cell) against truth."""
    out = []
    ny, nx = chm.shape
    X, Y = np.meshgrid((np.arange(nx) + 0.5) * cell, (np.arange(ny) + 0.5) * cell)
    for x0, y0, r, h in V._trees(np.random.default_rng(39)):
        m = (X - x0) ** 2 + (Y - y0) ** 2 < r * r
        out.append([round(float(h), 2), round(float(chm[m].max()), 2)])
    e = np.array([b - a for a, b in out])
    return dict(pairs=out, mean_err=round(float(e.mean()), 2),
                rmse=round(float(np.sqrt(np.mean(e ** 2))), 2))


# ------------------------------------------------------------------ main
def main():
    t_start = time.time()
    OUT.mkdir(exist_ok=True)
    shots, pl = plan()
    files = photos(shots)
    t_ph = time.time() - t_start
    feats = features(files)
    pairs, mstats = match(feats, shots)
    cam, pt, uv, npts = tracks(feats, pairs)
    rng = np.random.default_rng(11)
    gcp_obs, chk_obs = marker_obs(shots, V.GCPS, rng), marker_obs(shots, V.CHECKS, rng)
    R_imu = np.array([s["imu"] for s in shots])
    true_C = np.array([s["C"] for s in shots])
    cases = {"GNSS only": ("gnss", SIG_GNSS, []),
             "GNSS + 5 GCPs": ("gnss", SIG_GNSS, list(V.GCPS)),
             "GNSS + 2 GCPs on one edge": ("gnss", SIG_GNSS, ["G1", "G2"]),
             "RTK, no GCPs": ("rtk", SIG_RTK, []),
             "RTK, focal length 0.5 % off": ("rtk", SIG_RTK, [])}
    sel, sp, ns = subset(cam, pt, npts)
    scam, suv = cam[sel], uv[sel]
    results, keep = {}, {}
    for name, (src, sig, gnames) in cases.items():
        t0 = time.time()
        C_rec = np.array([s[src] for s in shots])
        fs = FOCAL_ERR if "focal" in name else 1.0       # real lens 0.5 % longer than assumed
        cen = K[:2, 2]
        c2, p2, uv2, Xm = prefilter(R_imu, C_rec, scam, sp, cen + (suv - cen) * fs, ns)
        # markers as extra points with their clicks; GCPs also carry surveyed coordinates
        c2, p2, uv2, Xm, gidx, gxyz = list(c2), list(p2), list(uv2), list(Xm), [], []
        for g in gnames:
            o = gcp_obs[g]
            k = len(Xm)
            Xm.append(triangulate(R_imu[[a for a, _, _ in o]], C_rec[[a for a, _, _ in o]],
                                  [(u, v) for _, u, v in o]))
            for a, u, v in o:
                c2.append(a)
                p2.append(k)
                uv2.append((u, v))
            gidx.append(k)
            x, y = V.GCPS[g]
            gxyz.append((x, y, float(V.ground(x, y))))
        c2, p2, uv2, Xm = np.array(c2), np.array(p2), np.array(uv2, float), np.array(Xm)
        gcp = (np.array(gidx), np.array(gxyz)) if gidx else None
        R, C, X, e, it1 = bundle(R_imu, C_rec, sig, c2, p2, uv2, Xm, gcp)
        bad_pts = np.unique(p2[e > 2.5])                 # drop bad matches, adjust again
        okp = ~np.isin(p2, bad_pts) | np.isin(p2, gidx)
        R, C, X, e, it2 = bundle(R_imu, C_rec, sig, c2[okp], p2[okp], uv2[okp], Xm, gcp,
                                 loss="linear", nfev=15)
        Xd, kept = densify(R, C, cam, pt, cen + (uv - cen) * fs, npts)
        errs = {}
        for cname, o in chk_obs.items():
            idx = [a for a, _, _ in o]
            Xc = triangulate(R[idx], C[idx], [tuple(cen + (np.array([u, v]) - cen) * fs)
                                              for _, u, v in o])
            x, y = V.CHECKS[cname]
            errs[cname] = (Xc - np.array([x, y, float(V.ground(x, y))])).tolist()
        E = np.array(list(errs.values()))
        results[name] = dict(
            rmse_h=round(float(np.sqrt(np.mean(E[:, 0] ** 2 + E[:, 1] ** 2))), 3),
            rmse_v=round(float(np.sqrt(np.mean(E[:, 2] ** 2))), 3),
            mean=[round(float(v), 3) for v in E.mean(0)],
            reproj_rms=round(float(np.sqrt(np.mean(e ** 2))), 3),
            cam_err=round(float(np.sqrt(np.mean(np.sum((C - true_C) ** 2, 1)))), 3),
            checks={k: [round(v, 3) for v in w] for k, w in errs.items()},
            tie_points=int(len(np.unique(p2[okp]))), obs=int(okp.sum()),
            dropped_points=int(len(bad_pts)), iterations=[int(it1), int(it2)],
            dense_points=int(len(Xd)), dense_kept=round(kept, 3),
            seconds=round(time.time() - t0))
        keep[name] = (R, C, Xd)
        print(name, results[name], flush=True)
    # products from the GNSS + 5 GCPs map
    R, C, X = keep["GNSS + 5 GCPs"]
    dem, _g, _tex = V.build()
    dsm, fill = dsm_from_points(X)
    tru = truth_dsm(dem)
    err = dsm - tru
    ortho = orthomosaic(R, C, dsm, files)
    dtm = ground_filter(dsm)
    tru_g = truth_dsm(_g)
    chm = dsm - dtm
    trees = tree_heights(chm)
    vol, vol_true_dsm = stock_volume(dsm), stock_volume(tru)
    open_ground = np.abs(tru - truth_dsm(_g)) < 0.05
    res = dict(
        plan=dict(photos=len(shots), lines=pl["lines"], gsd_cm=round(pl["gsd"] * 100, 2),
                  foot=[round(v, 1) for v in pl["foot"]], dx=round(pl["dx"], 2),
                  dy=round(pl["dy"], 2), interval_s=round(pl["dx"] / SPEED, 2)),
        match=dict(pairs_tried=len(mstats), pairs_kept=len(pairs),
                   mean_inliers=round(float(np.mean([s[3] for s in mstats])), 1),
                   inlier_ratio=round(float(np.sum([s[3] for s in mstats]) /
                                            np.sum([s[2] for s in mstats])), 3),
                   points=int(npts), observations=int(len(cam)),
                   views_per_point=round(len(cam) / npts, 2),
                   features_per_image=round(float(np.mean([len(f[0]) for f in feats])), 0)),
        cases=results,
        dsm=dict(cell=0.5, filled=round(float(fill), 3),
                 rmse_all=round(float(np.sqrt(np.mean(err ** 2))), 3),
                 rmse_ground=round(float(np.sqrt(np.mean(err[open_ground] ** 2))), 3),
                 mae_ground=round(float(np.mean(np.abs(err[open_ground]))), 3),
                 p95_abs=round(float(np.percentile(np.abs(err), 95)), 3)),
        dtm=dict(rmse=round(float(np.sqrt(np.mean((dtm - tru_g) ** 2))), 3),
                 mae=round(float(np.mean(np.abs(dtm - tru_g))), 3),
                 p95=round(float(np.percentile(np.abs(dtm - tru_g), 95)), 3)),
        trees=trees,
        volume=dict(true=round(V.stock_volume_true(), 1), from_true_dsm=round(vol_true_dsm, 1),
                    from_map=round(vol, 1),
                    error_pct=round(100 * (vol - V.stock_volume_true()) /
                                    V.stock_volume_true(), 1)),
        time_s=dict(photos=round(t_ph), total=round(time.time() - t_start)))
    (OUT / "mapping.json").write_text(json.dumps(res, indent=1))
    first = cv2.cvtColor(cv2.imread(str(files[60])), cv2.COLOR_BGR2RGB)
    (i0, j0), m0 = max(((k, v) for k, v in pairs.items() if k[0] == 60),
                       key=lambda kv: len(kv[1]))
    np.savez_compressed(
        OUT / "mapping.npz", ortho=ortho[::4, ::4][::-1], dsm=dsm[::-1], dsm_err=err[::-1],
        cams_true=true_C, cams_gnss=np.array([s["gnss"] for s in shots]), cams_est=C,
        pts=X[::3], photo=first, pair=np.array([i0, j0]),
        m_a=feats[i0][0][m0[:, 0]], m_b=feats[j0][0][m0[:, 1]],
        photo_b=cv2.cvtColor(cv2.imread(str(files[j0])), cv2.COLOR_BGR2RGB),
        truth_ortho=_tex_small(), truth_dsm=tru[::-1], dtm=dtm[::-1], chm=chm[::-1])
    print(json.dumps(res, indent=1))


def _tex_small():
    _d, _g, tex = V.build()
    return tex[::20, ::20][::-1]


if __name__ == "__main__":
    main()
