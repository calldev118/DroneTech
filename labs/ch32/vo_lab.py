"""Lab 32.3: visual odometry from RD-2's downward camera, and the camera-IMU time offset.

RD-2 flies a survey leg at 30 m, 5 m/s: 120 m east, a half circle of 25 m radius,
120 m west (318 m, 64 s). Its attitude follows the flight: 2.9 deg nose-down for drag
at 5 m/s (the Chapter 31 twin's drag), 5.8 deg of bank in the turn, and a random
wobble of about 2 deg from gusts. The camera (camera.py) takes 30 frames/s of the
village (images/ch32/ground-village.jpg, 10 cm per pixel, ASSUMED).

Visual odometry for a downward camera over flat ground, as Ingenuity's was:
    1. find corners in one frame (Shi-Tomasi) and track them into the next
       (pyramidal Lucas-Kanade), keeping only those that track back to within 0.5 px;
    2. turn each pixel into a ray, rotate it into a level frame with the attitude at
       that frame's time, and meet the ground at the measured height (barometer,
       0.15 m noise);
    3. the ground does not move, so the camera moved by minus the change in the
       ground points' positions: take the median over all tracks.

The same tracks are then used five ways: right; with no attitude (the camera assumed
level); with the attitude 40 ms late (a camera-IMU time offset); with the height 5 %
high; and, for the offset, a sweep that finds it again from the data alone.
Then 40 s at 2 m/s over the Thar sand ripples (Lab 32.2), from 10, 25 and 40 m, and
from 10 m with the sand's contrast turned down (`faint()`).

Run:  tools/sitl/venv/bin/python labs/ch32/vo_lab.py      (about 4 minutes)
Out:  results/vo.json, results/vo_series.npz, results/flow_example.npz
      (`vo_lab.py flow` makes only the flow-vector example; `vo_lab.py faint` only the
      contrast sweep)
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

import camera as CAM
import features_lab as FL

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G = 9.80665
FPS = 30.0
DRAG_TILT = math.atan((0.1149 * 5 + 0.01486 * 25) / (1.8976 * G))   # Ch 31 twin, 5 m/s


def path(t, h, v, half=60.0, r=25.0):
    """Position, velocity, acceleration on the leg (east, half circle, west)."""
    L1 = 2 * half
    L2 = math.pi * r
    s = v * t
    if s < L1:
        return (np.array([-r, -half + s, -h]), np.array([0, v, 0.0]), np.zeros(3))
    if s < L1 + L2:
        a = (s - L1) / r                                  # angle round the turn
        p = np.array([-r * math.cos(a), half + r * math.sin(a), -h])
        vel = v * np.array([math.sin(a), math.cos(a), 0])
        acc = v * v / r * np.array([math.cos(a), -math.sin(a), 0])
        return p, vel, acc
    s2 = s - L1 - L2
    return (np.array([r, half - s2, -h]), np.array([0, -v, 0.0]), np.zeros(3))


def wobble(rng, n, dt, deg=2.0):
    """Random roll and pitch wobble: white noise through two first-order filters
    (corner 1 Hz), scaled to `deg` rms. The first 5 s are thrown away: a filter
    started from one raw sample would begin with a tilt many times too large."""
    warm = int(5.0 / dt)
    w = rng.normal(size=(n + warm, 2))
    a = math.exp(-2 * math.pi * 1.0 * dt)
    for _ in range(2):
        for k in range(1, n + warm):
            w[k] = a * w[k - 1] + (1 - a) * w[k]
    w = w[warm:]
    return np.radians(deg) * w / w.std(axis=0)


def attitude(vel, acc, wob):
    """R_nb: thrust along -body z balancing gravity, the manoeuvre and drag; nose along
    the velocity; then the wobble."""
    v = np.linalg.norm(vel[:2])
    drag_dir = -vel / max(v, 1e-6)
    f = acc - np.array([0, 0, G]) - G * math.tan(DRAG_TILT) * drag_dir * (v > 0.1)
    z = -f / np.linalg.norm(f)                            # body z (down) in NED
    yaw = math.atan2(vel[1], vel[0])
    x0 = np.array([math.cos(yaw), math.sin(yaw), 0])
    y = np.cross(z, x0); y /= np.linalg.norm(y)
    x = np.cross(y, z)
    R = np.column_stack([x, y, z])
    return R @ CAM.rot_nb(wob[0], wob[1], 0.0)


def attitudes(h, v, T, rng):
    """Attitude at 400 Hz. The manoeuvre's acceleration passes a 0.3 s lag first, as a
    drone rolls into a turn over a fraction of a second rather than in one step."""
    n = int(T * 400)
    wob = wobble(rng, n, 1 / 400)
    a = math.exp(-1 / 400 / 0.3)
    acc_f, R = np.zeros(3), []
    for k in range(n):
        _, vel, acc = path(k / 400, h, v)
        acc_f = a * acc_f + (1 - a) * acc
        R.append(attitude(vel, acc_f, wob[k]))
    return np.arange(n) / 400, R


def fly(tex, res, h, v, rng, seconds=None):
    """Render the flight and track features; return the truth and the tracks."""
    T = seconds or (240 + math.pi * 25) / v
    t400, R400 = attitudes(h, v, T, rng)
    g = CAM.Ground(tex, res, levels=7)
    times = np.arange(0, T - 0.01, 1 / FPS)
    pos, R_all, frames_trk, n_tracks = [], [], [], []
    prev = None
    gftt = dict(maxCorners=300, qualityLevel=0.01, minDistance=12, blockSize=7)
    lk = dict(winSize=(21, 21), maxLevel=3,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    for t in times:
        p = path(t, h, v)[0]
        R = R400[int(round(t * 400))]
        img = g.render(p, R, blur=0.5, noise=2.0, rng=rng)
        pos.append(p), R_all.append(R)
        if prev is not None:
            p0 = cv2.goodFeaturesToTrack(prev, **gftt)
            if p0 is None:
                frames_trk.append((np.zeros((0, 2)), np.zeros((0, 2)))), n_tracks.append(0)
            else:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, img, p0, None, **lk)
                pb, st2, _ = cv2.calcOpticalFlowPyrLK(img, prev, p1, None, **lk)
                ok = (st.ravel() == 1) & (st2.ravel() == 1) & (
                    np.linalg.norm((pb - p0).reshape(-1, 2), axis=1) < 0.5)
                frames_trk.append((p0.reshape(-1, 2)[ok], p1.reshape(-1, 2)[ok]))
                n_tracks.append(int(ok.sum()))
        prev = img
    return dict(t=times, pos=np.array(pos), R=R_all, trk=frames_trk,
                n_tracks=np.array(n_tracks), t400=t400, R400=R400)


def ground_pts(px, R_nb, h):
    rays = np.column_stack([px, np.ones(len(px))]) @ np.linalg.inv(CAM.K).T
    rn = rays @ (R_nb @ CAM.R_BC).T
    return rn[:, :2] * (h / rn[:, 2:3])


def vo(F, rng, delay=0.0, level=False, h_scale=1.0, baro=0.15):
    """Integrate the camera's motion. `delay`: the attitude used is this many seconds
    older than the frame; `level`: no attitude at all."""
    t, pos = F["t"], F["pos"]
    # height from the estimator: barometer noise smoothed over about 2 s
    a = math.exp(-1 / FPS / 2.0)
    e = rng.normal(0, baro * math.sqrt((1 + a) / (1 - a)), len(t))
    for k in range(1, len(t)):
        e[k] = a * e[k - 1] + (1 - a) * e[k]
    h_meas = -pos[:, 2] + e
    est = [pos[0].copy()]
    vel, agree = [], []
    for k, (a, b) in enumerate(F["trk"], start=1):
        if len(a) < 6:
            vel.append(np.full(2, np.nan)); est.append(est[-1].copy()); continue
        def att(i):
            if level:
                return CAM.rot_nb(0, 0, math.atan2(F["R"][i][1, 0], F["R"][i][0, 0]))
            j = int(round((t[i] - delay) * 400))
            return F["R400"][min(max(j, 0), len(F["R400"]) - 1)]
        g0 = ground_pts(a, att(k - 1), h_scale * h_meas[k - 1])
        g1 = ground_pts(b, att(k), h_scale * h_meas[k])
        d = np.median(g0 - g1, axis=0)
        # consistency: share of tracks that agree with the median motion within 0.5 px
        tol = 0.5 * h_meas[k] / CAM.F
        agree.append(float(np.mean(np.linalg.norm(g0 - g1 - d, axis=1) < tol)))
        vel.append(d * FPS)
        e = est[-1].copy(); e[:2] += d; e[2] = pos[k, 2]
        est.append(e)
    vel = np.array(vel)
    v_true = np.diff(pos[:, :2], axis=0) * FPS
    err = vel - v_true
    good = ~np.isnan(err[:, 0])
    est = np.array(est)
    drift = np.linalg.norm(est[-1, :2] - pos[-1, :2])
    dist = np.sum(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1))
    return dict(v_err_rms=round(float(np.sqrt(np.mean(np.sum(err[good] ** 2, 1)))), 3),
                v_err_max=round(float(np.max(np.linalg.norm(err[good], axis=1))), 3),
                drift_m=round(float(drift), 2), dist_m=round(float(dist), 1),
                drift_pct=round(float(100 * drift / dist), 2),
                lost_frames=int((~good).sum()),
                agree_pct=round(100 * float(np.median(agree)), 1)), est, vel


def jitter(vel):
    """High-pass energy of the velocity: what is left after a 1 s moving average."""
    v = vel[~np.isnan(vel[:, 0])]
    k = int(FPS)
    sm = np.vstack([np.convolve(v[:, i], np.ones(k) / k, mode="same") for i in (0, 1)]).T
    return float(np.sqrt(np.mean(np.sum((v - sm)[k:-k] ** 2, 1))))


def flow_example():
    """Flow vectors for the figure: one frame pair 0.1 s apart at 5 m/s, 30 m up, level
    and with 2 deg of roll, and the rolled pair with the rotation removed (the gyro's
    job, Chapter 18's flow = v/h - omega)."""
    tex, res = FL.textures()["village"]
    g = CAM.Ground(tex, res, levels=7)
    p0 = np.array([0.0, 0.0, -30.0])
    p1 = p0 + np.array([0.5, 0.0, 0.0])
    R0, R1 = CAM.rot_nb(0, 0, 0), CAM.rot_nb(math.radians(2.0), 0, 0)
    a = g.render(p0, R0, blur=0.5)
    pts = cv2.goodFeaturesToTrack(a, maxCorners=120, qualityLevel=0.01, minDistance=40,
                                  blockSize=7)
    out = dict(img=a, p0=pts.reshape(-1, 2))
    for name, R in (("level", R0), ("rolled", R1)):
        b = g.render(p1, R, blur=0.5)
        q, st, _ = cv2.calcOpticalFlowPyrLK(a, b, pts, None, winSize=(21, 21), maxLevel=3)
        out[name], out[name + "_ok"] = q.reshape(-1, 2), st.ravel() == 1
    rays = np.column_stack([out["rolled"], np.ones(len(pts))]) @ np.linalg.inv(CAM.K).T
    r = rays @ ((R0 @ CAM.R_BC).T @ (R1 @ CAM.R_BC)).T      # into the level camera
    out["derotated"] = r[:, :2] / r[:, 2:3] * CAM.F + CAM.K[:2, 2]
    np.savez_compressed(OUT / "flow_example.npz", **out)
    for k in ("level", "rolled", "derotated"):
        print("flow example:", k, np.round(np.median(out[k] - out["p0"], axis=0), 2))


def faint(out, series):
    """The sand from 10 m with its contrast turned down (1, 0.3, 0.1, 0.03 of the
    photograph's), as flat light or fine dust makes it: when does tracking fail, and
    what do the texture measures say? Noise stays at 2 grey levels."""
    tex, res = FL.textures()["sand"]
    m = float(tex.mean())
    rows = []
    for c in (1.0, 0.3, 0.1, 0.03):
        t = np.clip(m + c * (tex.astype(np.float32) - m), 0, 255).astype(np.uint8)
        rng = np.random.default_rng(33)
        S = fly(t, res, h=10.0, v=2.0, rng=rng, seconds=40.0)
        r, est, vel = vo(S, np.random.default_rng(2), baro=0.05)
        img = CAM.Ground(t, res, levels=7).render(S["pos"][0], S["R"][0], blur=0.5,
                                                  noise=2.0, rng=np.random.default_rng(4))
        fast, lap = FL.texture_strength(img)
        r |= dict(contrast=c, tracks_median=int(np.median(S["n_tracks"])), fast=fast,
                  laplacian_std=lap)
        rows.append(r)
        series[f"faint{c}_est"], series[f"faint{c}_pos"] = est, S["pos"]
        print("faint", r)
    out["faint"] = rows


def main():
    if sys.argv[1:] == ["flow"]:                   # only the figure's example
        flow_example()
        return
    if sys.argv[1:] == ["faint"]:                  # only the contrast sweep, added to
        out = json.loads((OUT / "vo.json").read_text())        # the saved results
        series = dict(np.load(OUT / "vo_series.npz"))
        faint(out, series)
        (OUT / "vo.json").write_text(json.dumps(out, indent=1))
        np.savez_compressed(OUT / "vo_series.npz", **series)
        return
    rng = np.random.default_rng(32)
    T = FL.textures()
    F = fly(*T["village"], h=30.0, v=5.0, rng=rng)
    out = dict(flight=dict(height_m=30, speed=5.0, fps=FPS,
                           drag_tilt_deg=round(math.degrees(DRAG_TILT), 2),
                           frames=len(F["t"]), tracks_median=int(np.median(F["n_tracks"])),
                           tracks_min=int(F["n_tracks"].min())))
    series = dict(t=F["t"], pos=F["pos"], n_tracks=F["n_tracks"])
    cases = dict(right={}, level=dict(level=True), late40=dict(delay=0.040),
                 height5=dict(h_scale=1.05))
    for name, kw in cases.items():
        r, est, vel = vo(F, np.random.default_rng(1), **kw)
        r["jitter"] = round(jitter(vel), 3)
        out[name] = r
        series[f"est_{name}"], series[f"vel_{name}"] = est, vel
        print(name, r)
    # find the offset again: the delay that makes the velocity least jittery
    trial = np.arange(-0.100, 0.1001, 0.005)
    true_late = 0.040
    J = []
    for d in trial:
        _, _, vel = vo(F, np.random.default_rng(1), delay=true_late + d)
        J.append(jitter(vel))
    J = np.array(J)
    best = float(trial[int(np.argmin(J))])
    out["offset_search"] = dict(true_offset_s=true_late, found_correction_s=round(-best, 3),
                                jitter_min=round(float(J.min()), 3),
                                jitter_at_zero_correction=round(float(J[np.argmin(
                                    np.abs(trial))]), 3))
    series["offset_trial"], series["offset_jitter"] = trial, J
    print("offset", out["offset_search"])
    # the sand: 40 s at 2 m/s, from 10, 25 and 40 m
    for h in (10, 25, 40):
        S = fly(*T["sand"], h=float(h), v=2.0, rng=rng, seconds=40.0)
        r, est, vel = vo(S, np.random.default_rng(2), baro=0.05)
        r |= dict(height_m=h, speed=2.0, gsd_cm=round(100 * h / CAM.F, 2),
                  tracks_median=int(np.median(S["n_tracks"])),
                  tracks_min=int(S["n_tracks"].min()))
        out[f"sand{h}"] = r
        series[f"sand{h}_n_tracks"], series[f"sand{h}_est"], series[f"sand{h}_pos"] = (
            S["n_tracks"], est, S["pos"])
        print("sand", h, r)
    faint(out, series)
    (OUT / "vo.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(OUT / "vo_series.npz", **series)
    flow_example()


if __name__ == "__main__":
    main()
