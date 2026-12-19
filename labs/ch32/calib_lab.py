"""Lab 32.1: calibrate a camera, then ask whether the calibration can be trusted.

Part A, a real camera: the 13 checkerboard photos that come with OpenCV
(data/opencv-left, 640 x 480, 9 x 6 inner corners; Apache License 2.0). Detect the
corners, refine them to a tenth of a pixel, and fit the pinhole model with Brown's
distortion (cv2.calibrateCamera). Report the RMS reprojection error and the result.

Part B, RD-2's camera (camera.py) where the true answer is known: draw an A3
checkerboard (10 x 7 squares of 40 mm, so 9 x 6 inner corners) through the true lens
at random poses, with blur and noise, and calibrate from three sets of 20 views:
    good    - tilted up to 45 deg, board anywhere in the image;
    frontal - board square to the camera (tilt under 3 deg);
    centre  - tilted, but the board only near the middle of the image.
The test that matters is not the RMS but the *model error*: how far, in pixels,
the fitted model puts a ray compared with the true lens, over the whole image.

Run:  tools/sitl/venv/bin/python labs/ch32/calib_lab.py      (about 20 s)
Out:  results/calib.json, results/calib_example.npz (for the figures)
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

import camera as CAM

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
PAT = (9, 6)
SQ = 0.040                                    # m, A3 board 10 x 7 squares
CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def board_points():
    g = np.zeros((PAT[0] * PAT[1], 3), np.float32)
    g[:, :2] = np.mgrid[0:PAT[0], 0:PAT[1]].T.reshape(-1, 2) * SQ
    return g


def find(gray):
    ok, c = cv2.findChessboardCorners(gray, PAT, cv2.CALIB_CB_ADAPTIVE_THRESH +
                                      cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), CRIT)


def part_a():
    files = sorted((HERE / "data" / "opencv-left").glob("left*.jpg"))
    obj, img, names = [], [], []
    for f in files:
        g = cv2.imread(str(f), cv2.IMREAD_GRAYSCALE)
        c = find(g)
        if c is not None:
            obj.append(board_points()), img.append(c), names.append(f.name)
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, (640, 480), None, None)
    per = []
    for o, i, r, t in zip(obj, img, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, D)
        d = p.reshape(-1, 2) - i.reshape(-1, 2)
        per.append(float(np.sqrt(np.mean(np.sum(d ** 2, axis=1)))))
    g = cv2.imread(str(files[11]), cv2.IMREAD_GRAYSCALE)   # left13: board near an edge
    und = cv2.undistort(g, K, D)
    np.savez_compressed(OUT / "calib_example.npz", raw=g, undist=und)
    return dict(images=len(files), used=len(names), rms_px=round(rms, 3),
                per_view_px=[round(x, 3) for x in per], fx=round(float(K[0, 0]), 1),
                fy=round(float(K[1, 1]), 1), cx=round(float(K[0, 2]), 1),
                cy=round(float(K[1, 2]), 1),
                dist=[round(float(x), 4) for x in D.ravel()], example=files[11].name,
                corners_per_view=PAT[0] * PAT[1])


# ----------------------------------------------------------------- Part B
SS = 2                                        # supersampling for anti-aliasing
U, V = np.meshgrid((np.arange(CAM.W * SS) + 0.5) / SS - 0.5,
                   (np.arange(CAM.H * SS) + 0.5) / SS - 0.5)
RAYS = cv2.undistortPoints(np.stack([U.ravel(), V.ravel()], 1)[:, None, :].astype(
    np.float64), CAM.K, CAM.DIST).reshape(-1, 2)      # true lens: pixel -> ray


def draw(R, t, rng, blur=0.6, noise=2.0):
    """Image of the board (pose R, t: board -> camera) through the true lens."""
    d = np.column_stack([RAYS, np.ones(len(RAYS))])
    n = R[:, 2]
    s = (n @ t) / (d @ n)
    P = d * s[:, None] - t
    xb, yb = (P @ R[:, 0]), (P @ R[:, 1])       # board coordinates, m
    i, j = np.floor(xb / SQ + 1), np.floor(yb / SQ + 1)   # squares, corner at (0,0)
    on = (i >= 0) & (i < PAT[0] + 1) & (j >= 0) & (j < PAT[1] + 1) & (s > 0)
    paper = (xb > -2 * SQ) & (xb < (PAT[0] + 1) * SQ) & (yb > -2 * SQ) & \
        (yb < (PAT[1] + 1) * SQ) & (s > 0)
    val = np.where(paper, 235.0, 60.0)
    val = np.where(on & ((i + j) % 2 == 0), 25.0, val)
    img = val.reshape(CAM.H * SS, CAM.W * SS)
    img = cv2.resize(img, (CAM.W, CAM.H), interpolation=cv2.INTER_AREA)
    img = cv2.GaussianBlur(img, (0, 0), blur) + rng.normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def random_pose(rng, kind):
    """Board pose so that it is in view; `kind` sets tilt and where in the image."""
    for _ in range(500):
        tilt = rng.uniform(0, 3) if kind == "frontal" else rng.uniform(15, 45)
        az = rng.uniform(0, 2 * math.pi)
        axis = np.array([math.cos(az), math.sin(az), 0.0])
        R, _ = cv2.Rodrigues(axis * math.radians(tilt))
        R = R @ cv2.Rodrigues(np.array([0, 0, rng.uniform(-0.4, 0.4)]))[0]
        z = rng.uniform(0.35, 0.60)
        if kind == "centre":
            u, v = rng.uniform(-0.12, 0.12) * CAM.W, rng.uniform(-0.12, 0.12) * CAM.H
            z = rng.uniform(0.55, 0.75)
        else:
            u, v = rng.uniform(-0.3, 0.3) * CAM.W, rng.uniform(-0.3, 0.3) * CAM.H
        ctr = np.array([u / CAM.F * z, v / CAM.F * z, z])
        mid = np.array([(PAT[0] - 1) * SQ / 2, (PAT[1] - 1) * SQ / 2, 0])
        t = ctr - R @ mid
        p, _ = cv2.projectPoints(board_points(), cv2.Rodrigues(R)[0], t, CAM.K, CAM.DIST)
        p = p.reshape(-1, 2)
        if (p[:, 0].min() > 15 and p[:, 0].max() < CAM.W - 15 and p[:, 1].min() > 15
                and p[:, 1].max() < CAM.H - 15):
            return R, t
    raise RuntimeError("no pose")


def model_error(K, D):
    """Pixel distance between where the fitted and the true lens map each ray, over a
    grid of the whole image (rays taken from the true lens)."""
    u, v = np.meshgrid(np.linspace(0, CAM.W - 1, 37), np.linspace(0, CAM.H - 1, 28))
    px = np.stack([u.ravel(), v.ravel()], 1)
    rays = cv2.undistortPoints(px[:, None, :], CAM.K, CAM.DIST).reshape(-1, 2)
    obj = np.column_stack([rays, np.ones(len(rays))])
    p, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3), K, D)
    e = np.linalg.norm(p.reshape(-1, 2) - px, axis=1)
    r = np.hypot(px[:, 0] - CAM.K[0, 2], px[:, 1] - CAM.K[1, 2])
    return e, r


def part_b(rng):
    out, curves = {}, {}
    for kind in ("good", "frontal", "centre"):
        obj, img = [], []
        while len(img) < 20:
            R, t = random_pose(rng, kind)
            c = find(draw(R, t, rng))
            if c is not None:
                obj.append(board_points()), img.append(c)
        rms, K, D, _, _ = cv2.calibrateCamera(obj, img, (CAM.W, CAM.H), None, None)
        e, r = model_error(K, D)
        edge = r > 0.8 * r.max()
        out[kind] = dict(rms_px=round(rms, 3), fx=round(float(K[0, 0]), 1),
                         fx_err_pct=round(float(100 * (K[0, 0] / CAM.F - 1)), 2),
                         cx=round(float(K[0, 2]), 1), cy=round(float(K[1, 2]), 1),
                         k1=round(float(D[0, 0]), 3), k2=round(float(D[0, 1]), 3),
                         model_err_mean_px=round(float(e.mean()), 2),
                         model_err_edge_px=round(float(e[edge].mean()), 2),
                         model_err_max_px=round(float(e.max()), 2))
        curves[kind] = np.column_stack([r, e])
    # what the bending costs if ignored: true lens against the ideal pinhole
    e0, r0 = model_error(CAM.K, np.zeros(5))
    out["no_distortion_model"] = dict(err_mean_px=round(float(e0.mean()), 1),
                                      err_max_px=round(float(e0.max()), 1))
    np.savez_compressed(OUT / "calib_curves.npz", **curves, none=np.column_stack([r0, e0]),
                        sample=draw(*random_pose(np.random.default_rng(7), "good"),
                                    np.random.default_rng(7)))
    return out


def main():
    OUT.mkdir(exist_ok=True)
    rng = np.random.default_rng(32)
    a = part_a()
    print("A:", a)
    b = part_b(rng)
    for k, v in b.items():
        print("B", k, v)
    res = dict(true=dict(f=round(CAM.F, 2), cx=CAM.K[0, 2], cy=CAM.K[1, 2],
                         dist=CAM.DIST.tolist(), hfov=round(CAM.HFOV, 2),
                         vfov=round(CAM.VFOV, 2)), real=a, rd2=b)
    (OUT / "calib.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
