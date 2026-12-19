"""Lab 34.5: GNSS lost 150 m from home; RD-2 comes back on another source.

RD-2 (ArduCopter 4.7.3 SITL, 5x real speed, a 3 m/s wind from the west) climbs to
10 m (R202 trusts the camera below 12 m), flies 150 m north in GUIDED and hovers. Then
GNSS is switched off (SIM_GPS1_ENABLE 0). One second later the companion computer
notices, as its monitor would, and:

    none     keeps sending "go home" with nothing else to navigate by: the EKF has
             no position source and its failsafe (FS_EKF_ACTION 1) lands RD-2
    flow     switches the EKF to source set 2, optical flow + rangefinder
             (EK3_SRC2_VELXY 5, MAV_CMD_SET_EKF_SOURCE_SET), then flies home
    vio      switches to source set 2 = external navigation (EK3_SRC2_POSXY 6,
             VELXY 6) fed by a simulated visual-inertial odometry at 20 Hz: the true
             position plus a drift of 1 % of the distance flown in one fixed direction
             and 5 cm of noise (ASSUMED, typical of published VIO results; the real
             figure comes from the Pi 5 in Chapter 39)
    flow30   as flow, flown at 30 m (beyond R202's 12 m)

The drone lands where it believes home is. Reported: the true distance from home at
touchdown, the largest gap between belief and truth, and the EKF's own messages.

    tools/sitl/venv/bin/python labs/ch34/gpsdenied_lab.py        # about 5 minutes
Writes results/gpsdenied.json and results/gpsdenied.npz (Figure 34.8).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

import sim34 as X

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
FAR = (150.0, 0.0)
SET_SOURCE = 42007                       # MAV_CMD_SET_EKF_SOURCE_SET (ardupilotmega)

BASE = dict(WP_ACC=2.5, SIM_WIND_SPD=3.0, SIM_WIND_DIR=270.0, EK3_SRC_OPTIONS=0,
            SIM_FLOW_ENABLE=1, FLOW_TYPE=10, RNGFND1_TYPE=100, RNGFND1_MAX=40.0,
            RNGFND1_MIN=0.2)
SOURCES = {
    "none": {},
    "flow": dict(EK3_SRC2_POSXY=0, EK3_SRC2_VELXY=5, EK3_SRC2_POSZ=1, EK3_SRC2_VELZ=0,
                 EK3_SRC2_YAW=1),
    "vio": dict(VISO_TYPE=1, EK3_SRC2_POSXY=6, EK3_SRC2_VELXY=6, EK3_SRC2_POSZ=1,
                EK3_SRC2_VELZ=0, EK3_SRC2_YAW=1, SIM_FLOW_ENABLE=0, FLOW_TYPE=0),
}


def fly(case):
    alt = 30.0 if case == "flow30" else 10.0
    src = "flow" if case.startswith("flow") else case
    p = dict(BASE, **SOURCES[src])
    rng = np.random.default_rng(7)
    with X.rd2(f"gnss-{case}", params=p) as s:
        vio = dict(err=np.zeros(2), last=None, dirn=None, t=-1.0, t_prev=0.0,
                   travelled=0.0)
        if src == "vio":
            a = rng.uniform(0, 2 * math.pi)
            vio["dirn"] = np.array([math.cos(a), math.sin(a)])

            def send_vio(t):
                if t - vio["t"] < 0.05:
                    return
                vio["t"] = t
                here = np.array([s.s["n"], s.s["e"]])
                vel = np.zeros(2)
                if vio["last"] is not None:
                    d = here - vio["last"]
                    step = float(np.linalg.norm(d))
                    vio["travelled"] += step
                    vio["err"] = vio["err"] + 0.01 * step * vio["dirn"]
                    # the camera's own measure of motion: true motion plus the same
                    # 1 % drift (never the EKF's estimate: that would feed it back)
                    vel = (d + 0.01 * step * vio["dirn"]) / (t - vio["t_prev"])
                vio["last"], vio["t_prev"] = here, t
                q = here + vio["err"] + rng.normal(0, 0.05, 2)
                usec = int(t * 1e6)
                yaw = math.radians(s.s["yaw"])
                s.link.mav.vision_position_estimate_send(
                    usec, q[0], q[1], s.s["ed"], math.radians(s.s["roll"]),
                    math.radians(s.s["pitch"]), yaw)
                vel = vel + rng.normal(0, 0.05, 2)
                s.link.mav.vision_speed_estimate_send(usec, vel[0], vel[1], s.s["vd"])
            s.on_tick = send_vio
        s.ready()
        s.takeoff(alt)
        s.goto(FAR[0], FAR[1], alt)
        s.run_until(lambda st: math.hypot(st["en"] - FAR[0], st["ee"] - FAR[1]) < 1.0, 120)
        s.run_for(5.0)
        t_loss = s.s["t"]
        s.set_param("SIM_GPS1_ENABLE", 0, check=False)
        s.run_for(1.0)
        res = dict(case=case, alt=alt, switch=None)
        if src != "none":
            res["switch"] = s.command(SET_SOURCE, 2)
        s.run_for(2.0)
        last = [0.0]

        def home_cmd(t):
            if t - last[0] >= 1.0 and s.s["mode"] == X.S.MODE_ID["GUIDED"]:
                last[0] = t
                s.goto(0.0, 0.0, alt)
        s.run_until(lambda st: math.hypot(st["en"], st["ee"]) < 1.0 or
                    st["mode"] != X.S.MODE_ID["GUIDED"], 120, step=home_cmd)
        t_home = s.s["t"]
        if s.s["mode"] == X.S.MODE_ID["GUIDED"]:
            s.mode("LAND")
        s.run_until(lambda st: not st["armed"], 180)
        s.run_for(2.0)
        T = s.table(t_loss)
        fly_ = T["armed"] > 0
        gap = np.hypot(T["n"] - T["en"], T["e"] - T["ee"])
        names = {**X.S.MODES, 21: "SMART_RTL"}
        modes = []
        for m in T["mode"]:
            nm = names.get(int(m), str(int(m)))
            if not modes or modes[-1] != nm:
                modes.append(nm)
        res.update(
            modes=modes,
            touchdown_from_home_m=round(float(np.hypot(T["n"][fly_][-1], T["e"][fly_][-1])), 2),
            believed_touchdown_m=round(float(np.hypot(T["en"][fly_][-1], T["ee"][fly_][-1])), 2),
            max_gap_m=round(float(gap[fly_].max()), 2),
            gap_at_home_cmd_end=round(float(gap[np.searchsorted(T["t"], t_home) - 1]), 2),
            seconds_after_loss=round(float(T["t"][fly_][-1] - t_loss), 1),
            texts=[(round(t - t_loss, 1), x) for t, x in s.texts if t >= t_loss - 1 and any(
                w in x for w in ("EKF", "GPS", "ailsafe", "source", "Source", "yaw"))][:10])
        # seconds from the loss to the first change of mode
        ch = np.nonzero(T["mode"] != T["mode"][0])[0]
        res["mode_change_s"] = round(float(T["t"][ch[0]] - t_loss), 1) if len(ch) else None
        if src == "vio":
            res["vio_travelled_m"] = round(vio["travelled"], 1)
            res["vio_drift_m"] = round(float(np.linalg.norm(vio["err"])), 2)
        print(res, flush=True)
        return res, np.c_[T["t"], T["n"], T["e"], T["en"], T["ee"]]


def main():
    cases = sys.argv[1:] or ["none", "flow", "vio", "flow30"]
    path = OUT / "gpsdenied.json"
    res = json.loads(path.read_text()) if path.exists() else {}
    npz = dict(np.load(OUT / "gpsdenied.npz")) if (OUT / "gpsdenied.npz").exists() else {}
    for c in cases:
        r, A = fly(c)
        res[c] = r
        npz[c] = A
    path.write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "gpsdenied.npz", **npz)


if __name__ == "__main__":
    main()
