"""Lab 32.2: find and match features between two views of the ground.

Two images from RD-2's camera (camera.py) of the same ground, as on two passes of a
survey: view A from 40 m, level; view B 12 m east and 5 m north of it, 6 m higher,
yawed 25 deg, rolled 6 deg and pitched 4 deg, 20 % darker, with sensor noise. The
ground is a real aerial photograph of a village (images/ch32/ground-village.jpg,
taken here as 10 cm per pixel, ASSUMED) or of rippled sand in the Thar desert
(images/ch32/thar-ripples.jpg, a patch of the photo tiled into a ground).

Two detectors (ORB, SIFT; OpenCV 5 moved AKAZE to its contrib modules), each
followed by the same steps:
    match descriptors (nearest neighbour, Lowe's ratio test 0.8),
    fit a homography with RANSAC (3 px), count inliers,
    compare the fitted homography with the true one (known from the poses) at a
    grid of image points: the "map error" in pixels.
Times are per 728 x 544 frame on the book's server, two threads.

Then a sweep: ORB on both grounds from several heights, with the number of FAST
corners and the Laplacian's spread as measures of how much texture is left.

Run:  tools/sitl/venv/bin/python labs/ch32/features_lab.py      (a few seconds)
Out:  results/features.json, results/features_matches.npz, results/features_sweep.npz
"""
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

import camera as CAM

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "results"
RES = 0.10                                    # m per texture pixel (ASSUMED)


def textures():
    """The village photo as it is; the sand patch tiled with random mirror images into a
    larger ground (ripples about 15 cm apart, ASSUMED, so 1.4 mm per pixel)."""
    v = cv2.imread(str(ROOT / "images/ch32/ground-village.jpg"), cv2.IMREAD_GRAYSCALE)
    s = cv2.imread(str(ROOT / "images/ch32/thar-ripples.jpg"), cv2.IMREAD_GRAYSCALE)
    s = s[int(s.shape[0] * 0.62):, :]            # the rippled foreground only
    rng = np.random.default_rng(5)
    rows = [np.hstack([cv2.flip(s, int(rng.integers(-1, 2))) for _ in range(4)])
            for _ in range(6)]
    return dict(village=(v, RES), sand=(np.vstack(rows), SAND_RES))


SAND_RES = 0.0014                             # m per pixel of the sand (ASSUMED)
POSE_A = dict(pos=(0.0, 0.0, -40.0), rpy=(0.0, 0.0, 0.0))
POSE_B = dict(pos=(5.0, 12.0, -46.0), rpy=(math.radians(6), math.radians(4),
                                             math.radians(25)))


def h_ground(pose, g):
    C, R_cn = CAM.cam_pose(pose["pos"], CAM.rot_nb(*pose["rpy"]))
    return CAM.plane_h(C, R_cn, g.n0, g.e0, g.res)


def views(tex, res, rng, h=40.0):
    """Views A and B, scaled to height h (the geometry above is for 40 m)."""
    k = h / 40.0
    pa = dict(pos=tuple(k * x for x in POSE_A["pos"]), rpy=POSE_A["rpy"])
    pb = dict(pos=tuple(k * x for x in POSE_B["pos"]), rpy=POSE_B["rpy"])
    g = CAM.Ground(tex, res, levels=7)
    a = g.render(pa["pos"], CAM.rot_nb(*pa["rpy"]), blur=0.5, noise=2.0, rng=rng)
    b = g.render(pb["pos"], CAM.rot_nb(*pb["rpy"]), blur=0.5, noise=0.0, rng=rng)
    b = np.clip(b * 0.8 + rng.normal(0, 2.0, b.shape), 0, 255).astype(np.uint8)
    H_true = h_ground(pb, g) @ np.linalg.inv(h_ground(pa, g))
    return a, b, H_true / H_true[2, 2]


DETECTORS = {
    "ORB": (lambda: cv2.ORB_create(nfeatures=1000), cv2.NORM_HAMMING),
    "SIFT": (lambda: cv2.SIFT_create(nfeatures=1000), cv2.NORM_L2),
}


def grid_err(H, H_true):
    u, v = np.meshgrid(np.linspace(20, CAM.W - 20, 15), np.linspace(20, CAM.H - 20, 11))
    p = np.stack([u.ravel(), v.ravel()], 1)[:, None, :].astype(np.float64)
    q1 = cv2.perspectiveTransform(p, H).reshape(-1, 2)
    q0 = cv2.perspectiveTransform(p, H_true).reshape(-1, 2)
    return float(np.median(np.linalg.norm(q1 - q0, axis=1)))


def run(name, a, b, H_true, keep=None):
    make, norm = DETECTORS[name]
    det = make()
    t0 = time.perf_counter()
    for _ in range(5):
        ka, da = det.detectAndCompute(a, None)
    t_det = (time.perf_counter() - t0) / 5 * 1000
    kb, db = det.detectAndCompute(b, None)
    r = dict(kp_a=len(ka), kp_b=len(kb), det_ms=round(t_det, 1))
    if da is None or db is None or len(ka) < 4 or len(kb) < 4:
        return r | dict(matches=0, inliers=0, ok=False)
    knn = cv2.BFMatcher(norm).knnMatch(da, db, k=2)
    good = [m[0] for m in knn if len(m) == 2 and m[0].distance < 0.8 * m[1].distance]
    r["matches"] = len(good)
    if len(good) < 8:
        return r | dict(inliers=0, ok=False)
    pa = np.float32([ka[m.queryIdx].pt for m in good])
    pb = np.float32([kb[m.trainIdx].pt for m in good])
    H, mask = cv2.findHomography(pa, pb, cv2.RANSAC, 3.0)
    if H is None:
        return r | dict(inliers=0, ok=False)
    inl = mask.ravel().astype(bool)
    # how many of the "inliers" are really right (within 3 px of the true mapping)
    true_b = cv2.perspectiveTransform(pa[:, None, :].astype(np.float64), H_true)
    right = np.linalg.norm(true_b.reshape(-1, 2) - pb, axis=1) < 3.0
    err = grid_err(H, H_true)
    r |= dict(inliers=int(inl.sum()), inlier_pct=round(100 * inl.mean(), 1),
              correct_matches=int(right.sum()), map_err_px=round(err, 2),
              ok=bool(err < 2.0))
    if keep is not None:
        keep[name] = dict(pa=pa[inl], pb=pb[inl], pa_out=pa[~inl], pb_out=pb[~inl])
    return r


def texture_strength(img):
    """FAST corners (threshold 20) and the spread of the Laplacian: how much there is
    to track at all."""
    n = len(cv2.FastFeatureDetector_create(20).detect(img))
    return n, round(float(cv2.Laplacian(img, cv2.CV_32F).std()), 1)


def main():
    rng = np.random.default_rng(32)
    T = textures()
    out, keep = dict(compare={}, sweep={}), {}
    a, b, H_true = views(*T["village"], rng)               # ORB against SIFT at 40 m
    for name in DETECTORS:
        out["compare"][name] = run(name, a, b, H_true, keep)
        print("village 40 m", name, out["compare"][name])
    np.savez_compressed(OUT / "features_matches.npz", a=a, b=b,
                        **{f"{k}_{n}": v for k, d in keep.items() for n, v in d.items()})
    heights = dict(village=(20, 40, 80), sand=(2, 5, 10, 20, 40))
    shots = {}
    for ground, hs in heights.items():
        out["sweep"][ground] = []
        for h in hs:
            a, b, H_true = views(*T[ground], rng, h=float(h))
            fast, lap = texture_strength(a)
            r = run("ORB", a, b, H_true)
            r |= dict(height_m=h, gsd_cm=round(100 * h / CAM.F, 2), fast=fast,
                      laplacian_std=lap)
            out["sweep"][ground].append(r)
            shots[f"{ground}_{h}"] = a
            print(ground, h, r)
    np.savez_compressed(OUT / "features_sweep.npz", **shots)
    (OUT / "features.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
