"""Lab 32.6: depth from a stereo pair, and a map built from it.

A forward-looking stereo pair: two of RD-2's cameras (camera.py, f = 463.8 px, rectified)
75 mm apart, the baseline of a Luxonis OAK-D Lite (sources/web-facts.md). RD-2 flies
1.5 m above textured ground; in front of it stand textured flat obstacles
(a pole, two trees' trunks drawn as boards, a wall) at 3 to 25 m, all facing the
camera, and a textured far background at 40 m. Textures are cut from the village
photograph (Lab 32.2). The true depth of every pixel is known exactly: each obstacle
faces the camera, and the ground's depth is set by the pixel's row.

Steps:
    1. render the left and right images (painter's order, far to near);
    2. disparity with OpenCV's semi-global matcher (StereoSGBM, 5 x 5 blocks);
    3. depth Z = f B / d; compare with the truth surface by surface: the depth error
       against Chapter 18's dZ = Z^2 dd / (f B), with dd the measured disparity error;
    4. a top-down occupancy map (10 cm cells) from the depth points, as a planner
       (Chapter 34) would use it.

Run:  tools/sitl/venv/bin/python labs/ch32/stereo_lab.py      (a few seconds)
Out:  results/stereo.json, results/stereo_maps.npz
"""
import json
from pathlib import Path

import cv2
import numpy as np

import camera as CAM
import features_lab as FL

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
B = 0.075                                    # m, OAK-D Lite baseline
# obstacles: (name, depth Z m, left x m, right x m, bottom y m, top y m) in the left
# camera's frame (x right, y down: y = +1.5 is the ground under the camera)
OBST = [("wall", 25.0, -14.0, 6.0, 1.5, -4.0),
        ("tree_r", 12.0, 2.0, 3.2, 1.5, -6.0),
        ("board", 8.0, -4.0, -1.5, 1.5, -0.5),
        ("tree_l", 6.0, -2.2, -1.6, 1.5, -5.0),
        ("pole", 3.0, 0.4, 0.6, 1.5, -2.5)]
FAR = 40.0


def plane_img(tex, Z, x0, x1, y0, y1, cam_x, out, zbuf, lab, label):
    """Draw the rectangle [x0, x1] x [y1, y0] at depth Z (texture scaled 2 cm per
    pixel) into the image of a camera at cam_x along the baseline."""
    res = 0.02
    w, h = int((x1 - x0) / res), int((y0 - y1) / res)
    t = cv2.resize(tex, (w, h), interpolation=cv2.INTER_AREA) if (
        tex.shape[1] < w or tex.shape[0] < h) else tex[:h, :w]
    # texture pixel (c, r) -> point (x0 + (c + .5) res, y1 + (r + .5) res, Z)
    A = np.array([[res, 0, x0 + 0.5 * res - cam_x], [0, res, y1 + 0.5 * res], [0, 0, Z]])
    Hm = CAM.K @ A
    img = cv2.warpPerspective(t, Hm, (CAM.W, CAM.H), flags=cv2.INTER_LINEAR)
    m = cv2.warpPerspective(np.ones(t.shape, np.float32), Hm, (CAM.W, CAM.H)) > 0.5
    out[m] = img[m]
    zbuf[m] = Z
    lab[m] = label


def ground(tex, cam_x, out, zbuf, lab, hgt=1.5, res=0.02):
    """The ground 1.5 m below the cameras, from 0.5 to 40 m ahead: a point (x, hgt, z)
    images at u = f x / z + cx, v = f hgt / z + cy, a homography of (x, z, 1)."""
    x0, z1 = -20.0, 40.0
    t = cv2.resize(tex, (int(40 / res), int(39.5 / res)), interpolation=cv2.INTER_AREA)
    A = np.array([[res, 0, x0 + 0.5 * res - cam_x], [0, -res, z1 - 0.5 * res], [0, 0, 1]])
    G = np.array([[CAM.F, CAM.K[0, 2], 0], [0, CAM.K[1, 2], hgt * CAM.F], [0, 1, 0]])
    Hm = G @ A
    img = cv2.warpPerspective(t, Hm, (CAM.W, CAM.H), flags=cv2.INTER_LINEAR)
    m = cv2.warpPerspective(np.ones(t.shape, np.float32), Hm, (CAM.W, CAM.H)) > 0.5
    out[m] = img[m]
    v = np.arange(CAM.H)[:, None] - CAM.K[1, 2]
    zg = np.where(v > 0, hgt * CAM.F / np.maximum(v, 1e-6), np.nan) * np.ones((1, CAM.W))
    zbuf[m] = zg[m]
    lab[m] = -3


def render(tex_far, texs, cam_x, rng):
    out = np.zeros((CAM.H, CAM.W), np.uint8)
    zbuf = np.full((CAM.H, CAM.W), np.nan)
    lab = np.full((CAM.H, CAM.W), -2, int)
    ground(tex_far, cam_x, out, zbuf, lab)
    plane_img(tex_far, FAR, -40, 40, 1.5, -30, cam_x, out, zbuf, lab, -1)
    for i, (name, Z, x0, x1, y0, y1) in enumerate(OBST):
        plane_img(texs[i], Z, x0, x1, y0, y1, cam_x, out, zbuf, lab, i)
    img = out.astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 0.5) + rng.normal(0, 2.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8), zbuf, lab


def main():
    rng = np.random.default_rng(32)
    v = FL.textures()["village"][0]
    crops = [v[r:r + 700, c:c + 1000] for r, c in
             ((0, 0), (700, 900), (300, 500), (100, 1300), (600, 100))]
    left, ztrue, lab = render(cv2.resize(v, (4000, 3000)), crops, 0.0, rng)
    right, _, _ = render(cv2.resize(v, (4000, 3000)), crops, B, rng)
    nd = 64
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=nd, blockSize=5,
                                 P1=8 * 25, P2=32 * 25, uniquenessRatio=10,
                                 speckleWindowSize=100, speckleRange=2,
                                 mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    disp = sgbm.compute(left, right).astype(np.float32) / 16.0
    valid = disp > 0.5
    z = np.where(valid, CAM.F * B / np.maximum(disp, 1e-3), np.nan)
    out = dict(baseline_m=B, f_px=round(CAM.F, 2), fB=round(CAM.F * B, 2),
               min_depth_m=round(CAM.F * B / (nd - 1), 2), surfaces={})
    surf = [("background", FAR, -1)] + [(o[0], o[1], i) for i, o in enumerate(OBST)]
    for name, Z, i in surf:
        m = (lab == i) & valid & np.isfinite(ztrue)
        # keep away from the edges of each surface, where blocks straddle two depths
        m &= cv2.erode((lab == i).astype(np.uint8), np.ones((9, 9))).astype(bool)
        e = z[m] - Z
        d_true = CAM.F * B / Z
        de = disp[m] - d_true                      # disparity error, bias and noise
        dd = float(np.sqrt(np.mean(de ** 2)))
        out["surfaces"][name] = dict(
            Z=Z, disparity_px=round(d_true, 2), pixels=int(m.sum()),
            valid_pct=round(100 * m.sum() / max(1, ((lab == i)).sum()), 1),
            median_err_m=round(float(np.median(e)), 3),
            rms_err_m=round(float(np.sqrt(np.mean(e ** 2))), 3),
            disp_bias_px=round(float(np.mean(de)), 3), disp_rms_px=round(dd, 3),
            predicted_m=round(Z * Z * dd / (CAM.F * B), 3),
            quarter_px_m=round(Z * Z * 0.25 / (CAM.F * B), 3))
        print(name, out["surfaces"][name])
    # occupancy map: 10 cm cells, 0-30 m ahead, +-10 m sideways; a cell is occupied
    # when at least 3 depth points between 0.3 m below and 2.5 m above the camera fall in it
    u, vv = np.meshgrid(np.arange(CAM.W), np.arange(CAM.H))
    X = (u - CAM.K[0, 2]) / CAM.F * z
    Y = (vv - CAM.K[1, 2]) / CAM.F * z
    keep = valid & (Y < 0.3) & (Y > -2.5) & (z < 30)
    gx = np.clip(((X[keep] + 10) / 0.1).astype(int), 0, 199)
    gz = np.clip((z[keep] / 0.1).astype(int), 0, 299)
    grid = np.zeros((300, 200), int)
    np.add.at(grid, (gz, gx), 1)
    occ = grid >= 3
    out["map"] = dict(cells_occupied=int(occ.sum()), cell_m=0.1)
    (OUT / "stereo.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(OUT / "stereo_maps.npz", left=left, right=right, disp=disp,
                        ztrue=ztrue, z=z, occ=occ)


if __name__ == "__main__":
    main()
