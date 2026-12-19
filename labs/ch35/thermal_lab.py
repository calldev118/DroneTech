"""Lab 35.4: what a thermal camera really measures, and how high and fast RD-2 may fly
to inspect a solar plant to IEC TS 62446-3.

Part A, radiometry. Planck's law integrated over the 8-14 um band gives the radiance
the bolometer sees from a surface at T. The camera turns radiance back into a
temperature, assuming an emissivity, a reflected temperature and an atmosphere. For a
module's glass (emissivity about 0.85, ASSUMED) reflecting a clear sky at -10 C
(ASSUMED) the lab finds the error with the camera left at emissivity 1, with the right
settings, and with the reflected temperature 20 K wrong; and what a true 20 K hot cell
looks like.

Part B, spot size. A 60-cell module (156 mm cells) with one hot cell (+15 K) and one
small hot point (30 mm across, +30 K; ASSUMED defects) is imaged by a 640 x 512, 13 mm,
12 um camera (NETD 50 mK, optics blur 0.5 px, ASSUMED) from 10 to 60 m. The lab finds
the apparent temperature of each defect, measured over a 3 x 3 pixel spot (the
standard's "real measuring spot").

Part C, smear. A microbolometer pixel responds like an RC circuit (time constant 10 ms,
ASSUMED): flying at v, the scene slides v x tau across it while it settles. The lab
images the module from 25 m at 0 to 8 m/s and finds how much each defect fades.

Part D, the plan: the ZT6 against the standard's Table 1, and the time to inspect a
1 MW plant (about 2 ha, ASSUMED) at the speeds Part C allows.

Writes results/thermal.json and thermal.npz (Figure 35.11).
Run: tools/sitl/venv/bin/python labs/ch35/thermal_lab.py   (about 20 s)
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy import integrate, ndimage

import payload as P

OUT = Path(__file__).resolve().parent / "results"
H, C0, KB = 6.62607015e-34, 2.99792458e8, 1.380649e-23
K0 = 273.15
EPS_GLASS, T_SKY, TAU_ATM = 0.85, -10.0, 0.98          # ASSUMED
T_MOD, T_AIR = 45.0, 32.0                              # module and air, deg C (ASSUMED)
CELL, NX, NY = 0.156, 6, 10                            # m, cells across and along
SPOT_D, D_SPOT, D_CELL = 0.030, 30.0, 15.0             # hot point size, its rise, cell rise
BLUR_PX = 0.5


def band_radiance(t_c, lo=8e-6, hi=14e-6):
    """W m^-2 sr^-1 in the band, for temperatures in deg C (scalar or array)."""
    def one(tk):
        f = lambda lam: 2 * H * C0 ** 2 / lam ** 5 / math.expm1(H * C0 / (lam * KB * tk))
        return integrate.quad(f, lo, hi)[0]
    t = np.atleast_1d(np.asarray(t_c, float)) + K0
    return np.array([one(x) for x in t]) if t.size > 1 else one(t[0])


TAB_T = np.linspace(-60, 200, 1301)
TAB_L = band_radiance(TAB_T)


def to_temp(L):
    return np.interp(L, TAB_L, TAB_T)


def seen(t_obj, eps=EPS_GLASS, t_refl=T_SKY, tau=TAU_ATM, t_atm=T_AIR):
    """Radiance reaching the camera."""
    return tau * (eps * np.interp(t_obj, TAB_T, TAB_L) +
                  (1 - eps) * np.interp(t_refl, TAB_T, TAB_L)) + (1 - tau) * np.interp(t_atm, TAB_T, TAB_L)


def camera_temp(L, eps=1.0, t_refl=T_SKY, tau=1.0, t_atm=T_AIR):
    """The camera's answer given its settings: undo the atmosphere and the reflection."""
    Lobj = (L - (1 - tau) * np.interp(t_atm, TAB_T, TAB_L)) / tau
    Lobj = (Lobj - (1 - eps) * np.interp(t_refl, TAB_T, TAB_L)) / eps
    return to_temp(Lobj)


def part_a():
    L30 = band_radiance(30.0)
    dLdT = (band_radiance(30.5) - band_radiance(29.5))
    L = seen(T_MOD)
    hot = seen(T_MOD + 20.0)
    cases = dict(
        eps1=float(camera_temp(L)),
        right=float(camera_temp(L, eps=EPS_GLASS, t_refl=T_SKY, tau=TAU_ATM)),
        refl_20K_wrong=float(camera_temp(L, eps=EPS_GLASS, t_refl=T_SKY + 20, tau=TAU_ATM)),
        eps_090=float(camera_temp(L, eps=0.90, t_refl=T_SKY, tau=TAU_ATM)))
    dT_eps1 = float(camera_temp(hot) - camera_temp(L))
    dT_right = float(camera_temp(hot, EPS_GLASS, T_SKY, TAU_ATM) -
                     camera_temp(L, EPS_GLASS, T_SKY, TAU_ATM))
    frac = band_radiance(30.0) / (5.670374419e-8 * (30 + K0) ** 4 / math.pi)
    return dict(L30=round(L30, 3), dLdT_30=round(dLdT, 4),
                pct_per_K=round(dLdT / L30 * 100, 3),
                netd_radiance_mW=round(0.050 * dLdT * 1e3, 3),
                band_fraction_30C=round(float(frac), 3),
                true_module=T_MOD, apparent={k: round(v, 2) for k, v in cases.items()},
                hot_true_dT=20.0, hot_dT_eps1=round(dT_eps1, 2), hot_dT_right=round(dT_right, 2))


def scene(res=0.002):
    """True temperature map (deg C) of one module, 2 mm grid, with 0.5 m of ground."""
    pad = 0.5
    w, h = NX * CELL + 2 * pad, NY * CELL + 2 * pad
    nx, ny = int(round(w / res)), int(round(h / res))
    x = (np.arange(nx) + 0.5) * res - pad
    y = (np.arange(ny) + 0.5) * res - pad
    X, Y = np.meshgrid(x, y)
    T = np.full((ny, nx), 38.0)                              # dry ground (ASSUMED)
    inside = (X >= 0) & (X <= NX * CELL) & (Y >= 0) & (Y <= NY * CELL)
    T[inside] = T_MOD
    gap = (np.abs((X % CELL) - CELL / 2) > CELL / 2 - 0.002) | (np.abs((Y % CELL) - CELL / 2) > CELL / 2 - 0.002)
    T[inside & gap] = T_MOD - 1.0
    cx, cy = 1.5 * CELL, 2.5 * CELL                          # the hot cell
    T[inside & (np.abs(X - cx) < CELL / 2 - 0.002) & (np.abs(Y - cy) < CELL / 2 - 0.002)] += D_CELL
    px, py = 4.5 * CELL, 7.5 * CELL                          # the hot point
    T[np.hypot(X - px, Y - py) <= SPOT_D / 2] += D_SPOT
    return T, res, pad, (cx, cy), (px, py)


def image(T, res, h, v=0.0, tau=P.TH_TAU, seed=0):
    """Radiance-average the scene over each pixel, blur, smear and add noise."""
    g = P.gsd(h)
    Lsc = np.interp(T, TAB_T, TAB_L)
    if v > 0:                                                # bolometer lag along x
        n = int(math.ceil(6 * v * tau / res)) + 1
        k = np.exp(-np.arange(n) * res / (v * tau))
        Lsc = ndimage.convolve1d(Lsc, k / k.sum(), axis=1, origin=-(n // 2), mode="nearest")
    f = g / res
    ny, nx = int(T.shape[0] / f), int(T.shape[1] / f)
    zoom = ndimage.zoom(Lsc, (ny / T.shape[0], nx / T.shape[1]), order=1, prefilter=False)
    # box-average properly: integrate with a uniform filter first, then sample
    box = ndimage.uniform_filter(Lsc, size=max(1, int(round(f))))
    yy = ((np.arange(ny) + 0.5) * f).astype(int).clip(0, T.shape[0] - 1)
    xx = ((np.arange(nx) + 0.5) * f).astype(int).clip(0, T.shape[1] - 1)
    img = box[np.ix_(yy, xx)] if f >= 1 else zoom
    img = ndimage.gaussian_filter(img, BLUR_PX)
    t = to_temp(img)
    rng = np.random.default_rng(seed)
    return t + rng.normal(0, P.TH_NETD, t.shape), g


def spot3(img, g, pad, xy):
    """Mean of the 3 x 3 pixels centred on the brightest pixel near xy."""
    i0, j0 = int((xy[1] + pad) / g), int((xy[0] + pad) / g)
    win = img[max(i0 - 3, 1):i0 + 4, max(j0 - 3, 1):j0 + 4]
    a, b = np.unravel_index(np.argmax(win), win.shape)
    i, j = max(i0 - 3, 1) + a, max(j0 - 3, 1) + b
    return float(img[i - 1:i + 2, j - 1:j + 2].mean()), float(img[i, j])


def part_b(T, res, pad, cell, pt):
    rows = []
    imgs = {}
    for h in (10.0, 20.0, 25.0, 32.5, 45.0, 60.0):
        img, g = image(T, res, h, seed=int(h))
        c3, cmax = spot3(img, g, pad, cell)
        p3, pmax = spot3(img, g, pad, pt)
        rows.append(dict(h=h, gsd_cm=round(g * 100, 2), cell_px=round(CELL / g, 1),
                         spot_px=round(SPOT_D / g, 2),
                         cell_3x3_dT=round(c3 - T_MOD, 2), point_3x3_dT=round(p3 - T_MOD, 2),
                         point_max_dT=round(pmax - T_MOD, 2)))
        if h in (10.0, 25.0, 60.0):
            imgs[f"img_h{int(h)}"] = img.astype(np.float32)
    return rows, imgs


def part_c(T, res, pad, cell, pt):
    rows = []
    imgs = {}
    for v in (0.0, 1.0, 2.0, 3.0, 5.0, 8.0):
        img, g = image(T, res, 25.0, v=v, seed=7)
        c3, _ = spot3(img, g, pad, cell)
        p3, pmax = spot3(img, g, pad, pt)
        rows.append(dict(v=v, smear_px=round(v * P.TH_TAU / g, 2),
                         cell_3x3_dT=round(c3 - T_MOD, 2), point_3x3_dT=round(p3 - T_MOD, 2),
                         point_max_dT=round(pmax - T_MOD, 2)))
        if v in (0.0, 5.0):
            imgs[f"img_v{int(v)}"] = img.astype(np.float32)
    return rows, imgs


def part_d():
    iec = P.IEC
    h_max = P.max_height_for_gsd(iec["max_cm_per_px"] / 100)
    checks = [
        ("band 8-14 um", "8-14 um", "pass"),
        ("NETD <= 0.1 K", f"{P.TH_NETD * 1e3:.0f} mK", "pass"),
        ("3 cm of module edge per pixel", f"at or below {h_max:.1f} m", "pass, if flown so"),
        ("absolute error < +-2 K", f"+-{P.TH_ACC:.0f} C (high gain)", "borderline"),
        ("photo camera about 30 x the IR pixels", f"{P.VIS_W * P.VIS_H / (P.TH_W * P.TH_H):.0f} x",
         "short of 30 x"),
        ("radiometric data stored, emissivity set", "not stated by SIYI", "check"),
    ]
    # time for a 1 MW plant (about 2 ha, ASSUMED) at 25 m, rows flown along their length
    area = 2.0e4
    across = P.footprint(25.0, P.TH_W)
    plans = []
    for v in (1.15, 2.0, 3.0, 5.0):
        spacing = across * (1 - 0.3)                         # 30 % side overlap
        t = area / (spacing * v) * 1.15                      # 15 % for the turns (ASSUMED)
        plans.append(dict(v=v, smear_px=round(v * P.TH_TAU / P.gsd(25.0), 2),
                          spacing_m=round(spacing, 2), minutes=round(t / 60, 1),
                          batteries=math.ceil(t / 60 / 18.0)))  # 18 min usable (ASSUMED)
    return dict(h_max=round(h_max, 1), checks=checks, plans=plans)


def main():
    res = dict(part_a=part_a())
    print(res["part_a"])
    T, r, pad, cell, pt = scene()
    res["part_b"], im_b = part_b(T, r, pad, cell, pt)
    for row in res["part_b"]:
        print(row)
    res["part_c"], im_c = part_c(T, r, pad, cell, pt)
    for row in res["part_c"]:
        print(row)
    res["part_d"] = part_d()
    print(res["part_d"])
    res["assumed"] = dict(eps_glass=EPS_GLASS, t_sky=T_SKY, tau_atm=TAU_ATM, t_module=T_MOD,
                          t_air=T_AIR, hot_cell=D_CELL, hot_point=D_SPOT, point_mm=SPOT_D * 1e3,
                          blur_px=BLUR_PX, bolometer_tau_ms=P.TH_TAU * 1e3)
    OUT.mkdir(exist_ok=True)
    (OUT / "thermal.json").write_text(json.dumps(res, indent=1))
    curve_t = np.linspace(-20, 150, 69)
    np.savez_compressed(OUT / "thermal.npz", curve_t=curve_t,
                        curve_L=np.interp(curve_t, TAB_T, TAB_L), truth=T[::5, ::5].astype(np.float32),
                        **im_b, **im_c)


if __name__ == "__main__":
    main()
