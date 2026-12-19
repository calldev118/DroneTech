"""Lab 32.4: how high can RD-2 see an ArUco landing marker, and how well can it measure it?

A pad lies on the village (Lab 32.2): an ArUco marker (DICT_4X4_50, id 0: a black frame
round 4 x 4 data cells, so 6 cells across) inside a white border one cell wide. Three
marker sizes (the black square's side): 0.30, 0.50 and 0.75 m. RD-2's camera
(camera.py, images already rectified) looks down from heights between 0.75 and 30 m,
with the pad anywhere in the middle 60 % of the image (and, for the last metre of
a landing, with RD-2 within 10 cm of the pad), the drone tilted up to 5 deg,
any heading, 0.7 px of blur and 3 grey levels of noise. 40 tries per case.

For every try: does OpenCV's ArucoDetector (default settings, corners refined to
sub-pixel) find id 0? If so, solvePnP (IPPE_SQUARE) gives the marker's position in
the camera frame; compare it with the truth, sideways and in range. The angles
ArduPilot's LANDING_TARGET wants, atan(x/z) and atan(y/z), are checked too.

Run:  tools/sitl/venv/bin/python labs/ch32/markers_lab.py      (about 1 minute)
Out:  results/markers.json, results/markers_shots.npz
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

import camera as CAM
import features_lab as FL

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
SIZES = (0.30, 0.50, 0.75)
HEIGHTS = (0.75, 1, 2, 4, 6, 8, 10, 12, 15, 20, 25, 30)
TRIES = 40


def detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.ArucoDetector(d, p)


def measure(det, img, size):
    """Find id 0; return the marker centre in the camera frame (x right, y down, z out)
    and the four corners, or None."""
    corners, ids, _ = det.detectMarkers(img)
    if ids is None or 0 not in ids.ravel():
        return None
    c = corners[list(ids.ravel()).index(0)].reshape(4, 2)
    s = size / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
    ok, rv, tv = cv2.solvePnP(obj, c.astype(np.float32), CAM.K, None,
                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (tv.ravel(), c) if ok else None


def trial(g, det, size, h, rng, centred=False):
    """One look at the pad from height h. Returns (found, sideways err, range err,
    angle err in deg, marker side in px)."""
    roll, pitch = rng.uniform(-5, 5, 2)
    yaw = rng.uniform(-180, 180)
    R = CAM.rot_nb(*np.radians([roll, pitch, yaw]))
    if centred:                                  # landing: within 10 cm of the pad
        C = np.array([*rng.uniform(-0.10, 0.10, 2), -h])
    else:                                        # anywhere in the middle 60 %
        u, v = rng.uniform(-0.3, 0.3) * CAM.W, rng.uniform(-0.3, 0.3) * CAM.H
        ray_n = R @ CAM.R_BC @ np.array([u / CAM.F, v / CAM.F, 1.0])
        C = -ray_n * (h / ray_n[2])              # camera so that the ray hits (0, 0, 0)
        C[2] = -h
    img = g.render(C, R, blur=0.7, noise=3.0, rng=rng)
    _, R_cn = CAM.cam_pose(C, R)
    truth = R_cn @ (np.zeros(3) - C)              # marker centre in the camera frame
    side_px = size * CAM.F / truth[2]
    m = measure(det, img, size)
    if m is None:
        return False, np.nan, np.nan, np.nan, side_px
    t, _ = m
    lat = float(np.linalg.norm(t[:2] - truth[:2]))
    rng_err = float(t[2] - truth[2])
    ang = max(abs(math.atan2(t[0], t[2]) - math.atan2(truth[0], truth[2])),
              abs(math.atan2(t[1], t[2]) - math.atan2(truth[1], truth[2])))
    return True, lat, rng_err, math.degrees(ang), side_px


def main():
    rng = np.random.default_rng(32)
    tex, res = FL.textures()["village"]
    det = detector()
    out, shots = {}, {}
    for size in SIZES:
        pad, frac = CAM.aruco_pad(0, px_per_cell=60)
        g = CAM.Ground(tex, res, levels=7)
        g.add_pad(pad, 0.0, 0.0, size / frac)
        rows = []
        for h in HEIGHTS:
            r = np.array([trial(g, det, size, float(h), rng) for _ in range(TRIES)],
                         dtype=float)
            found = r[:, 0] > 0
            row = dict(height_m=h, detect_pct=round(100 * found.mean(), 1),
                       side_px=round(float(np.median(r[:, 4])), 1),
                       cell_px=round(float(np.median(r[:, 4])) / 6, 2))
            if found.any():
                row |= dict(lat_err_cm=round(100 * float(np.median(r[found, 1])), 2),
                            lat_err_p95_cm=round(100 * float(np.percentile(r[found, 1], 95)), 2),
                            range_err_cm=round(100 * float(np.median(np.abs(r[found, 2]))), 2),
                            angle_err_deg=round(float(np.median(r[found, 3])), 3))
            rows.append(row)
            print(size, row)
        # the last metre of a landing: RD-2 within 10 cm of the pad
        low = []
        for h in (0.5, 0.75, 1.0, 1.5):
            r = np.array([trial(g, det, size, h, rng, centred=True) for _ in range(TRIES)])
            low.append(dict(height_m=h, detect_pct=round(100 * float(np.mean(r[:, 0] > 0)), 1)))
        print(size, "centred", low)
        # the highest height with at least 90 % detection, and its marker size in px
        ok = [x for x in rows if x["detect_pct"] >= 90]
        out[f"{size:.2f}"] = dict(rows=rows, centred=low, pad_side_m=round(size / frac, 3),
                                  max_h_90=max(x["height_m"] for x in ok) if ok else 0,
                                  side_px_at_max=min(x["side_px"] for x in ok) if ok else 0)
        # example frames for the figure
        R0 = CAM.rot_nb(math.radians(3), math.radians(-2), math.radians(20))
        for h in (2, 10, 20):
            C = (0.4, -0.3, -float(h))
            img = g.render(C, R0, blur=0.7, noise=3.0, rng=rng)
            uv, _ = CAM.project(*CAM.cam_pose(C, R0), np.zeros((1, 3)))
            u, v = int(round(uv[0, 0])), int(round(uv[1, 0]))
            shots[f"m{int(size * 100)}_{h}"] = img
            shots[f"crop{int(size * 100)}_{h}"] = img[v - 36:v + 36, u - 48:u + 48]
    # the window: biggest marker that still fits the image at PLND_ALT_MIN 0.75 m
    fit = 2 * 0.75 * math.tan(math.radians(CAM.VFOV / 2))
    out["fit_at_0p75_m"] = round(fit, 3)
    (OUT / "markers.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(OUT / "markers_shots.npz", **shots)


if __name__ == "__main__":
    main()
