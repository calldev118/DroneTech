"""Lab 35.1: an image sensor's noise, exposure and shutter.

Part A, photon transfer. A simulated CMOS sensor with known truth (below, ASSUMED values
typical of a small-pixel sensor) takes pairs of flat frames at 30 light levels. From the
mean and the variance of each pair the lab recovers the conversion gain, the read noise
and the full well the way a camera test bench does (the photon-transfer method of
EMVA 1288), and from them the dynamic range and the best signal-to-noise ratio.

Part B, exposure and motion blur. How long may the shutter stay open at RD-2's survey
speed, for the ZT6's visible camera, and how much does the thermal camera smear, which
has no shutter at all (its pixels respond with a time constant)?

Part C, rolling shutter. The ZT6's visible camera reads its 2,160 rows one after another
(readout 30 ms for the frame, ASSUMED). The lab works out, at the full 4K resolution, how
far the picture stretches in forward flight and leans in a yaw turn, and how each row
shifts when the frame vibrates by 0.10 deg at 83 Hz (RD-2's 1x rotor frequency, amplitude
ASSUMED), with and without the gimbal's 12 Hz rubber balls (R50). A spinning two-blade
propeller seen by the same shutter shows the bent blades of the chapter's photo.

Writes results/sensor.json and results/sensor.npz (Figure 35.3).
Run: tools/sitl/venv/bin/python labs/ch35/sensor_lab.py   (a few seconds)
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
import payload as P

cv2.setNumThreads(2)
OUT = HERE / "results"

# ---------------------------------------------------------------- Part A: the sensor's truth
TRUTH = dict(qe=0.60, gain=0.25, read_e=2.5, full_well=10_000, prnu=0.01, offset=64.0,
             bits=12)                    # gain in DN per electron (ASSUMED values)


def flat_pair(photons, rng, n=200):
    """Two flat frames (DN) for a mean of `photons` per pixel."""
    T = TRUTH
    prnu = 1 + T["prnu"] * np.random.default_rng(7).standard_normal((n, n))  # fixed pattern
    out = []
    for _ in range(2):
        e = rng.poisson(photons * T["qe"] * prnu).astype(float)
        e = np.minimum(e, T["full_well"])
        e += rng.normal(0, T["read_e"], e.shape)
        dn = np.round(T["offset"] + T["gain"] * e)
        out.append(np.clip(dn, 0, 2 ** T["bits"] - 1))
    return out


def photon_transfer(rng):
    levels = np.geomspace(5, 2.2 * TRUTH["full_well"] / TRUTH["qe"], 30)
    dark = flat_pair(0, rng)
    mean, var = [], []
    for ph in levels:
        a, b = flat_pair(ph, rng)
        mean.append(0.5 * (a.mean() + b.mean()) - 0.5 * (dark[0].mean() + dark[1].mean()))
        var.append(np.var(a - b) / 2 - np.var(dark[0] - dark[1]) / 2)   # temporal only
    mean, var = np.array(mean), np.array(var)
    dark_var = np.var(dark[0] - dark[1]) / 2
    sat = int(np.argmax(var))                    # variance collapses after saturation
    lin = (mean > 20) & (mean < 0.7 * mean[sat])
    K, c = np.polyfit(mean[lin], var[lin], 1)    # var = K * mean (+ c)
    read_e = math.sqrt(dark_var) / K
    fw = mean[sat] / K
    return dict(levels=levels, mean=mean, var=var, sat=sat, K=K, read_e=read_e,
                full_well=fw, dr_db=20 * math.log10(fw / read_e), snr_max=math.sqrt(fw))


# ---------------------------------------------------------------- Part B: exposure and blur
def sunny_exposure(ev, fnum, iso=100):
    """Exposure time from an exposure value at ISO 100: t = N^2 / 2^EV."""
    return fnum ** 2 / 2 ** ev * 100 / iso


def blur_px(v, t, gsd):
    return v * t / gsd


# ---------------------------------------------------------------- Part C: a rolling shutter
def transmissibility(f, fn, zeta=0.1):
    r = f / fn
    return math.sqrt((1 + (2 * zeta * r) ** 2) / ((1 - r * r) ** 2 + (2 * zeta * r) ** 2))


def propeller(readout, rpm=5002.0, n=360, blades=2, chord=0.12, t0=0.0):
    """A two-blade propeller filling the frame, seen by a rolling shutter: a pixel is
    dark if a blade covers it at the time its row is read."""
    y, x = np.mgrid[0:n, 0:n]
    xc, yc = x - n / 2 + 0.5, y - n / 2 + 0.5
    r = np.hypot(xc, yc) / (n / 2)
    t = t0 + readout * y / n
    ang = np.arctan2(yc, xc) - 2 * math.pi * rpm / 60 * t
    phase = np.mod(ang * blades / (2 * math.pi), 1.0)
    width = chord / (np.maximum(r, 0.15) * 2 * math.pi / blades)    # blade's angular share
    blade = ((phase < width) | (phase > 1 - 1e-9)) & (r > 0.12) & (r < 0.98)
    hub = r < 0.12
    return np.where(blade | hub, 40, 225).astype(np.uint8)


def main():
    rng = np.random.default_rng(35)
    res = {}
    # A
    pt = photon_transfer(rng)
    res["ptc"] = dict(truth=TRUTH, gain_fit=round(pt["K"], 4), read_e_fit=round(pt["read_e"], 2),
                      full_well_fit=round(pt["full_well"]), dr_db=round(pt["dr_db"], 1),
                      snr_max=round(pt["snr_max"], 1), snr_max_db=round(20 * math.log10(pt["snr_max"]), 1))
    print("PTC:", res["ptc"])
    # B
    gsd25 = P.vis_gsd(P.RD2_SURVEY_H)
    expo = {}
    for name, ev in (("sun", 15), ("overcast", 12), ("dusk", 9)):
        t = sunny_exposure(ev, P.VIS_FNUM)
        expo[name] = dict(ev=ev, t_s=t, one_over=round(1 / t), blur_5=round(blur_px(5, t, gsd25), 2),
                          blur_10=round(blur_px(10, t, gsd25), 2))
    t_half = 0.5 * gsd25 / P.RD2_SURVEY_V
    th_gsd = P.gsd(P.RD2_SURVEY_H)
    res["exposure"] = dict(gsd_vis_cm=round(gsd25 * 100, 2), cases=expo,
                           t_max_half_px_5ms=round(t_half * 1e3, 2),
                           thermal_gsd_cm=round(th_gsd * 100, 2),
                           thermal_tau_ms=P.TH_TAU * 1e3,
                           thermal_smear_px_5=round(blur_px(5, P.TH_TAU, th_gsd), 2),
                           thermal_smear_px_2=round(blur_px(2, P.TH_TAU, th_gsd), 2),
                           thermal_v_for_half_px=round(0.5 * th_gsd / P.TH_TAU, 2))
    print("exposure:", res["exposure"])
    # C
    H4, fpx = P.VIS_H, P.VIS_FPX
    t_ro = P.VIS_READOUT
    f_vib, amp = 83.4, math.radians(0.10)
    T_iso = transmissibility(f_vib, 12.0)
    rows = np.arange(H4)
    shift = amp * fpx * np.sin(2 * math.pi * f_vib * t_ro * rows / H4 + 0.3)
    res["rolling"] = dict(
        readout_ms=t_ro * 1e3, row_time_us=round(t_ro / H4 * 1e6, 2),
        stretch_px_5=round(5 * t_ro / gsd25, 1), stretch_px_10=round(10 * t_ro / gsd25, 1),
        stretch_pct_10=round(100 * 10 * t_ro / gsd25 / H4, 2),
        yaw_rate_dps=30, yaw_in_readout_deg=round(30 * t_ro, 2),
        yaw_lean_px=round(math.radians(30 * t_ro) * P.VIS_W / 2, 1),
        vib_hz=f_vib, vib_deg=0.10, wobble_px=round(amp * fpx, 2),
        cycles_in_frame=round(f_vib * t_ro, 2), iso_fn_hz=12.0,
        iso_transmissibility=round(T_iso, 4), wobble_isolated_px=round(amp * fpx * T_iso, 3))
    prop_g = propeller(0.0)
    prop_r = propeller(P.VIS_READOUT)
    res["propeller"] = dict(rpm=5002, revs_in_readout=round(5002 / 60 * P.VIS_READOUT, 2))
    print("rolling:", res["rolling"], res["propeller"])
    OUT.mkdir(exist_ok=True)
    (OUT / "sensor.json").write_text(json.dumps(res, indent=1, default=float))
    np.savez_compressed(OUT / "sensor.npz", ptc_mean=pt["mean"], ptc_var=pt["var"],
                        ptc_sat=pt["sat"], prop_global=prop_g, prop_rolling=prop_r,
                        rows=rows, shift=shift, shift_iso=shift * T_iso)


if __name__ == "__main__":
    main()
