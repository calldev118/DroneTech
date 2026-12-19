"""Lab 35.2: plan a mapping survey, fly it, check the photos, and stream the video.

Part A, the plan. The ZT6's visible camera (3840 x 2160, 84.5 deg) photographs a
200 m x 150 m site from 25 m: GSD 1.18 cm, footprint 45.4 m across the track and 25.5 m
along it. For 80 % forward and 70 % side overlap (Chapter 38's photogrammetry needs
both) the plan has lines 12.5 m apart and a picture every 5.1 m at 5 m/s. The plan is
written as a QGroundControl .plan and passed through Chapter 34's mission check.

Part B, the flight. ArduCopter 4.7.3 SITL flies it twice in a 4 m/s wind from the north
with the camera triggered by distance (CAM1_TYPE 1, servo on output 9): "always" keeps
the trigger distance on from the first line to the last (pictures in the turns too);
"lines" switches it on and off at each line (DO_SET_CAM_TRIGG_DIST). Every
CAMERA_FEEDBACK message is kept. The lab measures the spacing of the pictures, counts the
wasted ones, and maps how many pictures see each point of the site, with the camera on
the gimbal (always straight down) and, for comparison, fixed to the frame (it tilts
with RD-2). It also works out the geotag error if the camera exposes 40 to 120 ms after
the trigger (ASSUMED) and nobody measures when.

Part C, the video. A nadir video along one survey line at 40 m (960 x 540, 30 frames/s,
grey; Chapter 32's village photograph as the ground) is encoded with H.264 and H.265 at
0.5 to 8 Mbit/s by ffmpeg (two threads); the lab measures the picture quality (PSNR)
and the largest frame, which sets the delay over RD-2's 9 Mbit/s radio (ASSUMED, Ch 27),
with ordinary key frames once a second and with x264's intra refresh.

Writes results/survey.json, survey.npz and plans/survey_map.plan (Figures 35.5 and 35.9).
Run: tools/sitl/venv/bin/python labs/ch35/survey_lab.py [plan|video]   (about 9 minutes;
`plan` alone takes seconds, `video` about 2 minutes)
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch34"))
sys.path.insert(0, str(ROOT / "labs" / "ch32"))
import payload as P                      # noqa: E402
import rd2_precheck as PC                # noqa: E402  Chapter 34's mission check

cv2.setNumThreads(2)
OUT = HERE / "results"
SITE = dict(n0=60.0, n1=210.0, e0=-100.0, e1=100.0)     # m from home
ALT = 25.0
V = 5.0
FWD, SIDE = 0.80, 0.70
LEAD = 15.0                                              # m before and after each line
WIND = dict(SIM_WIND_SPD=4.0, SIM_WIND_DIR=0.0, SIM_WIND_TURB=1.0)
P_HOME = (28.6129, 77.2295, 216.0)       # the book's Delhi home (Chapters 3, 22, 31)


def plan():
    g = P.vis_gsd(ALT)
    across, along = P.VIS_W * g, P.VIS_H * g             # long side across the track
    trigg = along * (1 - FWD)
    spacing_max = across * (1 - SIDE)
    width = SITE["n1"] - SITE["n0"]
    n_lines = math.ceil(width / spacing_max) + 1
    spacing = width / (n_lines - 1)
    lines = []
    for k in range(n_lines):
        n = SITE["n0"] + k * spacing
        e_a, e_b = SITE["e0"] - LEAD, SITE["e1"] + LEAD
        lines.append(((n, e_a), (n, e_b)) if k % 2 == 0 else ((n, e_b), (n, e_a)))
    length = sum(math.dist(a, b) for a, b in lines) + spacing * (n_lines - 1)
    photos_est = sum(math.floor((SITE["e1"] - SITE["e0"]) / trigg) + 1 for _ in lines)
    return dict(gsd_cm=g * 100, across_m=across, along_m=along, trigg_m=trigg,
                spacing_max_m=spacing_max, spacing_m=spacing, n_lines=n_lines, lines=lines,
                length_m=length, time_s=length / V, photos_est=photos_est,
                photo_rate_hz=V / trigg)


def write_and_check(pl):
    route = [(0, 0, ALT, PC.TAKEOFF)]
    for a, b in pl["lines"]:
        route += [(a[0], a[1], ALT, PC.WAYPOINT), (b[0], b[1], ALT, PC.WAYPOINT)]
    route.append((0, 0, 0, PC.RTL))
    d = OUT / "plans"
    d.mkdir(parents=True, exist_ok=True)
    path = d / "survey_map.plan"
    PC.write_plan(path, P_HOME, route)
    lim = dict(PC.RD2)
    lim.update(wp_spd=V)
    r = PC.check(str(path), limits=lim)
    return [dict(rule=x["rule"], result=x["result"], detail=x["detail"]) for x in r], PC.verdict(r)


# ---------------------------------------------------------------- Part B: SITL
def steps(pl, mode):
    out = [("speed", V)]
    first = True
    for a, b in pl["lines"]:
        out.append(("wp", a[0], a[1], ALT))
        if mode == "lines" or first:
            out.append(("trigg", pl["trigg_m"]))
            first = False
        out.append(("wp", b[0], b[1], ALT))
        if mode == "lines":
            out.append(("trigg", 0.0))
    if mode == "always":
        out.append(("trigg", 0.0))
    return out


def fly(pl, mode):
    import sim35 as X
    params = dict(CAM1_TYPE=1, SERVO9_FUNCTION=10, WP_SPD=V,
                  RTL_ALT_M=ALT)
    params.update(WIND)
    with X.rd2(f"survey-{mode}", params=params) as s:
        s.ready()
        end = pl["lines"][-1][1]
        up, ok = X.fly_mission(s, X.mission(s.link, steps(pl, mode), alt0=ALT), end, 1800)
        s.run_for(3.0)
        tab = s.table()
        photos = np.array(s.photos, float) if s.photos else np.zeros((0, 8))
        return dict(upload=up, reached=ok, texts=s.texts[-8:]), photos, tab


def footprints_count(photos, pl, gimbal, res=0.5):
    """How many pictures see each cell of the site (0.5 m cells)."""
    n = np.arange(SITE["n0"], SITE["n1"] + 1e-6, res)
    e = np.arange(SITE["e0"], SITE["e1"] + 1e-6, res)
    EE, NN = np.meshgrid(e, n)
    cnt = np.zeros_like(NN, dtype=np.int16)
    hx, hy = pl["along_m"] / 2, pl["across_m"] / 2        # camera x along the track
    for t, pn, pe, alt, roll, pitch, yaw, _ in photos:
        yaw_r = math.radians(yaw)
        cn, ce = pn, pe
        if not gimbal:                                      # camera fixed to the frame
            dx = alt * math.tan(math.radians(pitch))        # nose down: looks ahead
            dy = -alt * math.tan(math.radians(roll))        # right roll: looks left
            cn += dx * math.cos(yaw_r) - dy * math.sin(yaw_r)
            ce += dx * math.sin(yaw_r) + dy * math.cos(yaw_r)
        # pictures are taken with the long side across the flight line (east-west lines)
        ln = NN - cn
        le = EE - ce
        u = ln * math.cos(yaw_r) + le * math.sin(yaw_r)     # along the nose
        w = -ln * math.sin(yaw_r) + le * math.cos(yaw_r)
        cnt += ((np.abs(u) <= hy) & (np.abs(w) <= hx)).astype(np.int16)
    return cnt


def analyse(pl, photos, tab):
    inside = ((photos[:, 1] >= SITE["n0"] - 2) & (photos[:, 1] <= SITE["n1"] + 2) &
              (photos[:, 2] >= SITE["e0"] - LEAD) & (photos[:, 2] <= SITE["e1"] + LEAD))
    on_line = np.array([min(abs(p[1] - a[0]) for a, _ in pl["lines"]) < 2.0 for p in photos])
    d = np.hypot(np.diff(photos[:, 1]), np.diff(photos[:, 2]))
    same_line = d < 2 * pl["trigg_m"]
    sp = d[same_line]
    out = dict(photos=int(len(photos)), on_lines=int((inside & on_line).sum()),
               wasted=int(len(photos) - (inside & on_line).sum()),
               spacing_mean=round(float(sp.mean()), 3), spacing_min=round(float(sp.min()), 3),
               spacing_max=round(float(sp.max()), 3),
               spacing_excess_mm=round(float((sp.mean() - pl["trigg_m"]) * 1000), 1),
               roll_abs_max=round(float(np.abs(photos[:, 4]).max()), 2),
               pitch_mean=round(float(photos[:, 5].mean()), 2))
    for gimbal in (True, False):
        c = footprints_count(photos, pl, gimbal)
        key = "gimbal" if gimbal else "fixed"
        out[key] = dict(min=int(c.min()), median=int(np.median(c)),
                        pct_ge9=round(float((c >= 9).mean() * 100), 1),
                        pct_lt5=round(float((c < 5).mean() * 100), 2))
        if gimbal:
            cnt_g = c
    # geotag error if the camera exposes 40-120 ms after the trigger and nobody knows when
    rng = np.random.default_rng(3)
    t, n, e = tab["t"], tab["n"], tab["e"]
    lag = rng.uniform(0.040, 0.120, len(photos))
    tn = np.interp(photos[:, 0] + lag, t, n) - np.interp(photos[:, 0], t, n)
    te = np.interp(photos[:, 0] + lag, t, e) - np.interp(photos[:, 0], t, e)
    err = np.hypot(tn, te)[on_line & inside]
    lagc = lag - lag.mean()
    tn2 = np.interp(photos[:, 0] + lag, t, n) - np.interp(photos[:, 0] + lag.mean(), t, n)
    te2 = np.interp(photos[:, 0] + lag, t, e) - np.interp(photos[:, 0] + lag.mean(), t, e)
    err2 = np.hypot(tn2, te2)[on_line & inside]
    out["geotag"] = dict(lag_ms=(40, 120), err_mean_m=round(float(err.mean()), 3),
                         err_max_m=round(float(err.max()), 3),
                         err_after_mean_lag_m_rms=round(float(np.sqrt((err2 ** 2).mean())), 3),
                         err_after_mean_lag_px=round(float(np.sqrt((err2 ** 2).mean()) /
                                                           (pl["gsd_cm"] / 100)), 1),
                         lag_spread_ms=round(float(np.std(lagc) * 1e3), 1))
    return out, cnt_g


# ---------------------------------------------------------------- Part C: the video
VW, VH, FPS, VALT, VSEC = 960, 540, 30, 40.0, 15.0


def video_frames():
    """Frame i of the nadir video: the village photograph laid on the ground at the
    video's own GSD (so the encoder sees detail in every pixel), plus 1.5 DN of sensor
    noise (ASSUMED), the same for the same frame every time it is drawn."""
    import camera as C32
    fpx = (VW / 2) / math.tan(P.VIS_HFOV / 2)
    gsd = VALT / fpx
    tex = cv2.imread(str(ROOT / "images" / "ch32" / "ground-village.jpg"))
    gr = C32.Ground(tex, gsd)
    K = np.array([[fpx, 0, (VW - 1) / 2], [0, fpx, (VH - 1) / 2], [0, 0, 1.0]])
    R_nb = C32.rot_nb(0, 0, math.radians(90))            # flying east, nose east
    A = np.array([[0.0, -gr.res, gr.n0 - 0.5 * gr.res], [gr.res, 0, gr.e0 + 0.5 * gr.res],
                  [0, 0, 1]])
    nfr = int(VSEC * FPS)

    def frame(i):
        e = -0.5 * V * VSEC + V * i / FPS
        C, R_cn = C32.cam_pose(np.array([0.0, e, -VALT]), R_nb)
        M = np.column_stack([R_cn[:, 0], R_cn[:, 1], -R_cn @ C])
        img = cv2.warpPerspective(gr.pyr[0], K @ M @ A, (VW, VH), flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_REFLECT).astype(np.float32)
        img += np.random.default_rng(i).normal(0, 1.5, img.shape).astype(np.float32)
        return np.clip(img + 0.5, 0, 255).astype(np.uint8)
    return frame, nfr, gsd


def encode(frame, nfr, codec, kbps, path, refresh=False):
    """refresh: x264's periodic intra refresh with a 0.1 s buffer, so that no frame is
    much bigger than the others (the low-delay set-up)."""
    buf = kbps // 10 if refresh else kbps
    enc = ["nice", "-n", "15", "ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo",
           "-pix_fmt", "gray", "-s", f"{VW}x{VH}", "-r", str(FPS), "-i", "-",
           "-c:v", codec, "-preset", "veryfast", "-b:v", f"{kbps}k", "-maxrate", f"{kbps}k",
           "-bufsize", f"{buf}k", "-g", str(FPS), "-pix_fmt", "yuv420p", "-threads", "2"]
    if refresh:
        enc += ["-x264-params", "intra-refresh=1"]
    if codec == "libx265":
        enc += ["-x265-params", "pools=2:frame-threads=1:log-level=error"]
    p = subprocess.Popen(enc + [str(path)], stdin=subprocess.PIPE)
    for i in range(nfr):
        p.stdin.write(frame(i).tobytes())
    p.stdin.close()
    p.wait()
    dec = subprocess.Popen(["nice", "-n", "15", "ffmpeg", "-loglevel", "error", "-threads", "2",
                            "-i", str(path), "-f", "rawvideo", "-pix_fmt", "gray", "-"],
                           stdout=subprocess.PIPE)
    mse = []
    for i in range(nfr):
        buf = dec.stdout.read(VW * VH)
        if len(buf) < VW * VH:
            break
        a = np.frombuffer(buf, np.uint8).reshape(VH, VW).astype(np.float32)
        mse.append(float(np.mean((a - frame(i).astype(np.float32)) ** 2)))
    dec.wait()
    probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                            "packet=size,flags", "-of", "csv=p=0", str(path)],
                           capture_output=True, text=True).stdout.split()
    sizes = [(int(x.split(",")[0]), "K" in x.split(",")[1]) for x in probe if "," in x]
    later = [s for s, _ in sizes[1:]]                        # every frame after the first
    psnr = 10 * math.log10(255 ** 2 / max(np.mean(mse), 1e-9))
    bits = path.stat().st_size * 8 / VSEC
    return dict(codec=codec + ("-refresh" if refresh else ""), kbps=kbps,
                psnr_db=round(psnr, 2), real_kbps=round(bits / 1e3),
                max_frame_kB=round(max(later) / 1e3, 1),
                mean_frame_kB=round(float(np.mean(later)) / 1e3, 2),
                max_frame_ms_on_link=round(max(later) * 8 / P.LINK_BPS * 1e3, 1))


def video():
    frame, nfr, gsd = video_frames()
    tmp = ROOT / "tools" / "sitl" / "run-ch35" / "video"
    tmp.mkdir(parents=True, exist_ok=True)
    res = []
    for codec in ("libx264", "libx265"):
        for kbps in (500, 1000, 2000, 4000, 8000):
            r = encode(frame, nfr, codec, kbps, tmp / f"{codec}_{kbps}.mp4")
            print(r)
            res.append(r)
    for kbps in (2000, 4000):
        r = encode(frame, nfr, "libx264", kbps, tmp / f"libx264_ir_{kbps}.mp4", refresh=True)
        print(r)
        res.append(r)
    sample = frame(nfr // 2)
    return dict(size=(VW, VH), fps=FPS, alt=VALT, gsd_cm=round(gsd * 100, 2), seconds=VSEC,
                raw_mbps=round(VW * VH * 8 * FPS / 1e6, 1), runs=res), sample





def main():
    arg = sys.argv[1] if len(sys.argv) > 1 else "all"
    OUT.mkdir(exist_ok=True)
    jpath = OUT / "survey.json"
    res = json.loads(jpath.read_text()) if jpath.exists() else {}
    npz = dict(np.load(OUT / "survey.npz")) if (OUT / "survey.npz").exists() else {}
    pl = plan()
    chk, verdict = write_and_check(pl)
    res["plan"] = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in pl.items()
                   if k != "lines"}
    res["plan"]["check"] = chk
    res["plan"]["verdict"] = verdict
    print(res["plan"])
    if arg in ("all", "fly"):
        for mode in ("always", "lines"):
            info, photos, tab = fly(pl, mode)
            a, cnt = analyse(pl, photos, tab)
            a.update(info)
            res[mode] = a
            print(mode, a)
            npz[f"{mode}_photos"] = photos
            npz[f"{mode}_n"], npz[f"{mode}_e"] = tab["n"], tab["e"]
            npz[f"{mode}_count"] = cnt
    if arg in ("all", "video"):
        res["video"], sample = video()
        npz["video_sample"] = sample
    jpath.write_text(json.dumps(res, indent=1, default=float))
    np.savez_compressed(OUT / "survey.npz", **npz)


if __name__ == "__main__":
    main()
