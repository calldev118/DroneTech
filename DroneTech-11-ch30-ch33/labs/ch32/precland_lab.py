"""Lab 32.5: ArUco precision landing for RD-2 in ArduCopter 4.7.3 SITL.

The pad (Lab 32.4's 0.50 m marker in a 0.67 m pad) lies 1.87 m from the point where
RD-2 believes home to be: Lab 29.2's horizontal RMS error of a single GPS fix. RD-2
takes off, climbs to 12 m, flies back over home and lands.

The camera is simulated outside the autopilot, as a companion computer would run it:
    * every 1/15 s of simulated time take the simulator's true pose (MAVLink SIM_STATE),
      render RD-2's camera image of the village with the pad (camera.py);
    * find the marker (ArucoDetector) and its position (solvePnP, IPPE_SQUARE);
    * hold the result for the camera's delay D (exposure, readout, processing), then
      send LANDING_TARGET in MAV_FRAME_BODY_FRD with angle_x = atan(x/z),
      angle_y = atan(y/z) and the distance, as ArduPilot's MAVLink backend reads them
      (libraries/AC_PrecLand/AC_PrecLand_MAVLink.cpp).
ArduPilot: PLND_ENABLED 1, PLND_TYPE 1 (MAVLink), Kalman-filter estimator, a downward
LiDAR in SITL (RNGFND1_TYPE 100, 12 m, as RD-2's TFmini-S). PLND_LAG tells it how
old each measurement is.

Five flights: GPS only; vision in calm air (D 60 ms, PLND_LAG 0.06); vision in 6 m/s
wind with SITL turbulence; and a slow camera (D 150 ms) in the same wind with
PLND_LAG left at its default 0.02 s, then set to 0.15 s. Each flight's touchdown is
read from the simulator's truth, not from what RD-2 believes.

Run:  tools/sitl/venv/bin/python labs/ch32/precland_lab.py      (about 9 minutes,
      the simulator runs in real time so that the camera keeps up)
Out:  results/precland.json, results/precland_series.npz
      (`precland_lab.py summary` redoes only the summary from the saved flights)
"""
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch31"))
import sitl31 as S                               # noqa: E402  Chapter 31's helper
from rd2_frame import frame_json                 # noqa: E402  corrected frame (Lab 31.1)
import camera as CAM                             # noqa: E402
import features_lab as FL                        # noqa: E402
import markers_lab as ML                         # noqa: E402

MAV = S.MAV
S.RUN = ROOT / "tools" / "sitl" / "run-ch32"
OUT = HERE / "results"
PAD = (1.30, 1.35)                               # m north, east of home: 1.87 m
MARKER = 0.50
CAM_HZ = 15.0
BASE = dict(PLND_ENABLED=1, PLND_TYPE=1, PLND_EST_TYPE=1, RNGFND1_TYPE=100,
            RNGFND1_MIN=0.1, RNGFND1_MAX=12.0, RNGFND1_ORIENT=25, LAND_SPD_MS=0.5)
WIND = dict(SIM_WIND_SPD=6.0, SIM_WIND_DIR=270.0, SIM_WIND_T=1, SIM_WIND_TURB=1.0)
CASES = {
    "gps": dict(vision=False, delay=0.06, params=dict(PLND_ENABLED=0)),
    "vision": dict(vision=True, delay=0.06, params=dict(PLND_LAG=0.06)),
    "vision_wind": dict(vision=True, delay=0.06, params=dict(PLND_LAG=0.06, **WIND)),
    "slow_lag_default": dict(vision=True, delay=0.15, params=dict(PLND_LAG=0.02, **WIND)),
    "slow_lag_set": dict(vision=True, delay=0.15, params=dict(PLND_LAG=0.15, **WIND)),
}


class Vision(S.SITL):
    """Chapter 31's SITL with the true pose kept from SIM_STATE."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.truth = None
        self.alt0 = None

    def _take(self, m):
        if m.get_type() == "SIM_STATE":
            n, e = S.ned(m.lat_int * 1e-7, m.lon_int * 1e-7, self.home)
            self.truth = (self.s["t"], n, e, m.alt, m.roll, m.pitch, m.yaw)
            return
        super()._take(m)


def fly(name, case, ground, det):
    p = dict(BASE, **case["params"])
    v = Vision(name, frame_json(corrected=True), params=p, speedup=1)
    log = dict(t=[], n=[], e=[], h=[], seen=[], sent=[])
    queue = deque()
    nxt = [0.0]
    stats = dict(frames=0, found=0, sent=0)
    with v:
        for msg, hz in (("SIM_STATE", 50), ("ATTITUDE", 50)):
            S.gcs.set_interval(v.link, getattr(MAV, f"MAVLINK_MSG_ID_{msg}"), hz)
        v.ready()
        v.run_for(2.0)
        v.alt0 = v.truth[3]                       # simulator altitude on the ground

        def camera(t):
            if v.truth is None:
                return
            tt, n, e, alt, r, pch, y = v.truth
            h = alt - v.alt0
            if t >= nxt[0]:
                nxt[0] = t + 1 / CAM_HZ
                log["t"].append(t), log["n"].append(n), log["e"].append(e), log["h"].append(h)
                seen = False
                if case["vision"] and h > 0.3 and v.s["armed"]:
                    stats["frames"] += 1
                    R = CAM.rot_nb(r, pch, y)
                    img = ground.render((n, e, -h), R, blur=0.7, noise=3.0)
                    m = ML.measure(det, img, MARKER)
                    if m is not None:
                        x, yy, z = m[0]
                        seen = True
                        stats["found"] += 1
                        queue.append((t + case["delay"], t, math.atan2(x, z),
                                      math.atan2(yy, z), float(np.linalg.norm(m[0]))))
                log["seen"].append(seen)
            while queue and queue[0][0] <= t:
                _, tc, ax, ay, dist = queue.popleft()
                v.link.mav.landing_target_send(int(tc * 1e6), 0, MAV.MAV_FRAME_BODY_FRD,
                                               ax, ay, dist, 0.0, 0.0)
                stats["sent"] += 1
                log["sent"].append(t)

        v.takeoff(12.0)
        v.goto(0.0, 0.0, 12.0)
        v.run_for(10.0, step=camera)
        t_land = v.s["t"]
        v.mode("LAND")
        v.run_until(lambda s: not s["armed"], 150, step=camera)
        v.run_for(1.0)
        tt, n, e, alt, *_ = v.truth
        texts = [x for x in v.texts if "lnd" in x[1].lower() or "land" in x[1].lower()]
    miss = math.hypot(n - PAD[0], e - PAD[1])
    res = dict(touch_n=round(n, 3), touch_e=round(e, 3), miss_m=round(miss, 3),
               land_time_s=round(tt - t_land, 1), **stats, texts=texts[:8],
               params={k: v for k, v in case["params"].items()})
    series = {k: np.array(x, float) for k, x in log.items()}
    return res, series


def summarise(out, series):
    """Distance from the pad while descending through three height bands, and the
    share of camera frames in which the marker was found."""
    pad = out["pad"]
    for name in CASES:
        if f"{name}_h" not in series:
            continue
        h, n, e = (series[f"{name}_{k}"] for k in ("h", "n", "e"))
        dist = np.hypot(n - pad["n"], e - pad["e"])
        top = np.where(h > 11.5)[0]
        after = np.arange(len(h)) >= (top[-1] if len(top) else 0)
        bands = {}
        for lo, hi in ((6, 10), (2, 6), (0.3, 2)):
            m = after & (h > lo) & (h < hi)
            bands[f"{lo}-{hi} m"] = dict(mean_cm=round(100 * float(dist[m].mean()), 1),
                                         max_cm=round(100 * float(dist[m].max()), 1))
        out[name]["bands"] = bands
        out[name]["seen_pct"] = round(100 * float(series[f"{name}_seen"][after].mean()), 1)


def main():
    if sys.argv[1:] == ["summary"]:                # recompute from the saved results
        out = json.loads((OUT / "precland.json").read_text())
        series = dict(np.load(OUT / "precland_series.npz"))
        summarise(out, series)
        (OUT / "precland.json").write_text(json.dumps(out, indent=1))
        return
    tex, res = FL.textures()["village"]
    pad, frac = CAM.aruco_pad(0, px_per_cell=60)
    ground = CAM.Ground(tex, res, levels=7)
    ground.add_pad(pad, PAD[0], PAD[1], MARKER / frac)
    det = ML.detector()
    out, series = dict(pad=dict(n=PAD[0], e=PAD[1], offset_m=round(math.hypot(*PAD), 3),
                                marker_m=MARKER)), {}
    names = sys.argv[1:] or list(CASES)
    for name in names:
        case = CASES[name]
        t0 = time.time()
        r, s = fly(f"pl-{name}", case, ground, det)
        r["wall_s"] = round(time.time() - t0, 1)
        out[name] = r
        for k, x in s.items():
            series[f"{name}_{k}"] = x
        print(name, {k: r[k] for k in r if k != "texts"})
        (OUT / "precland.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(OUT / "precland_series.npz", **series)
    summarise(out, series)
    (OUT / "precland.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
