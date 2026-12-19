"""RD-2's downward navigation camera, and a renderer of the ground beneath it (Ch 32).

The camera
    Raspberry Pi Global Shutter Camera: Sony IMX296, 1456 x 1088 pixels of 3.45 um,
    global shutter, 60 frames/s at full size (Raspberry Pi documentation, see
    sources/web-facts.md). The lens is an M12 lens of 3.2 mm focal length (ASSUMED).
    The labs process images binned 2 x 2, 728 x 544 pixels of 6.9 um, so
        f = 3.2 mm / 6.9 um = 463.8 px,  HFOV 76.3 deg,  VFOV 60.8 deg.
    DIST is a lens distortion typical of a wide M12 lens (ASSUMED); Lab 32.1 measures
    how well a calibration recovers it.

Frames (Chapter 4): the world is NED with the ground at d = 0; the body is FRD; the
camera is OpenCV's (x right, y down, z along the optical axis). The camera looks
straight down with the top of the image towards the nose, so
    camera x = body y (right),  camera y = -body x (tail),  camera z = body z (down).
This is the convention ArduPilot's LANDING_TARGET handler assumes for a downward
sensor (libraries/AC_PrecLand/AC_PrecLand_MAVLink.cpp).

The renderer
    The ground is a flat, textured plane (a real aerial photograph, scaled to metres)
    with optional flat pads (a marker image with a white border). A camera image is
    the plane's homography H = K [r1 r2 t] A, where A turns texture pixels into metres
    north and east. A texture pyramid keeps the texture from aliasing when the drone
    is high; pads are drawn from their own sharp image. Optional blur and noise.
"""
import math

import cv2
import numpy as np

cv2.setNumThreads(2)                        # keep the shared server light

PIX_M = 2 * 3.45e-6                         # binned pixel pitch, m
F_M = 3.2e-3                                # lens focal length, m (ASSUMED)
W, H = 728, 544
F = F_M / PIX_M                             # 463.77 px
K = np.array([[F, 0, (W - 1) / 2], [0, F, (H - 1) / 2], [0, 0, 1.0]])
DIST = np.array([-0.28, 0.07, 0.0004, -0.0003, -0.008])   # k1 k2 p1 p2 k3 (ASSUMED)
HFOV = math.degrees(2 * math.atan(W / 2 / F))
VFOV = math.degrees(2 * math.atan(H / 2 / F))
R_BC = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])     # camera axes in the body


def rot_nb(roll, pitch, yaw):
    """Body-to-NED rotation from Euler angles in radians (Chapter 4, Z-Y-X)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


def cam_pose(pos_ned, R_nb, offset_b=(0.0, 0.0, 0.0)):
    """Camera centre (NED) and the NED-to-camera rotation."""
    R_nc = R_nb @ R_BC
    C = np.asarray(pos_ned, float) + R_nb @ np.asarray(offset_b, float)
    return C, R_nc.T


def plane_h(C, R_cn, n0, e0, res):
    """Homography from an image of the ground (rows south, columns east, `res` m per
    pixel, top-left pixel edge at n0, e0) into the camera image."""
    A = np.array([[0.0, -res, n0 - 0.5 * res], [res, 0, e0 + 0.5 * res], [0, 0, 1]])
    M = np.column_stack([R_cn[:, 0], R_cn[:, 1], -R_cn @ C])
    return K @ M @ A


def project(C, R_cn, pts_ned):
    """Pixel coordinates (ideal, undistorted camera) of NED points."""
    p = (np.asarray(pts_ned, float) - C) @ R_cn.T
    return K[:2, :2] @ (p[:, :2] / p[:, 2:3]).T + K[:2, 2:3], p[:, 2]


class Ground:
    """A flat textured ground with pads. The texture's centre is at (0, 0) NED."""

    def __init__(self, texture, res, levels=6):
        t = texture if texture.ndim == 2 else cv2.cvtColor(texture, cv2.COLOR_BGR2GRAY)
        self.res = res
        self.n0 = t.shape[0] * res / 2
        self.e0 = -t.shape[1] * res / 2
        self.pyr = [t]
        for _ in range(levels):
            p = self.pyr[-1]
            h2, w2 = p.shape[0] // 2 * 2, p.shape[1] // 2 * 2
            self.pyr.append(cv2.resize(p[:h2, :w2], (w2 // 2, h2 // 2),
                                       interpolation=cv2.INTER_AREA))
        self.pads = []

    def add_pad(self, img, n, e, size):
        """A square pad image `size` metres across, centred at (n, e)."""
        r = size / img.shape[0]
        pyr = [img]
        while pyr[-1].shape[0] > 16:
            p = pyr[-1]
            pyr.append(cv2.resize(p, (p.shape[1] // 2, p.shape[0] // 2),
                                  interpolation=cv2.INTER_AREA))
        self.pads.append(dict(pyr=pyr, n0=n + size / 2, e0=e - size / 2, res=r))

    def render(self, pos_ned, R_nb, blur=0.0, noise=0.0, rng=None, offset_b=(0, 0, 0)):
        C, R_cn = cam_pose(pos_ned, R_nb, offset_b)
        gsd = max(-C[2], 0.05) / F                     # metres per pixel at nadir
        lvl = int(np.clip(math.floor(math.log2(max(gsd / self.res, 1.0))), 0,
                          len(self.pyr) - 1))
        r = self.res * 2 ** lvl
        Hm = plane_h(C, R_cn, self.n0, self.e0, r)
        img = cv2.warpPerspective(self.pyr[lvl], Hm, (W, H), flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_REFLECT).astype(np.float32)
        for p in self.pads:
            k = int(np.clip(math.floor(math.log2(max(gsd / p["res"], 1.0))), 0,
                            len(p["pyr"]) - 1))
            src = p["pyr"][k]
            rr = p["res"] * p["pyr"][0].shape[0] / src.shape[0]
            Hp = plane_h(C, R_cn, p["n0"], p["e0"], rr)
            pad = cv2.warpPerspective(src, Hp, (W, H), flags=cv2.INTER_LINEAR)
            mask = cv2.warpPerspective(np.ones_like(src, np.float32), Hp, (W, H),
                                       flags=cv2.INTER_LINEAR)
            img = img * (1 - mask) + pad.astype(np.float32) * mask
        if blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), blur)
        if noise > 0:
            rng = rng or np.random.default_rng()
            img = img + rng.normal(0, noise, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)


def aruco_pad(marker_id=0, px_per_cell=40, border_cells=1, dictionary=None):
    """An ArUco marker (4 x 4 bits, DICT_4X4_50) with a white border of `border_cells`
    cells, as printed on a landing pad. Returns (image, marker side / pad side)."""
    d = dictionary or cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    cells = d.markerSize + 2                         # 4 data cells + black frame
    m = cv2.aruco.generateImageMarker(d, marker_id, cells * px_per_cell)
    b = border_cells * px_per_cell
    pad = cv2.copyMakeBorder(m, b, b, b, b, cv2.BORDER_CONSTANT, value=255)
    return pad, cells / (cells + 2 * border_cells)
