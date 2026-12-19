"""Lab 40.4: investigate a crash from its log, then from a model of Ingenuity's Flight 6.

Part 1 (SITL). RD-2 hovers at 20 m in ArduCopter 4.7.3 SITL; then motor 1 stops dead
(SIM_ENGINE_FAIL 1, SIM_ENGINE_MUL 0), as when an ESC fails (the Velos accident, AAIB
Bulletin 4/2020). The autopilot is left to do what it does. Afterwards the script reads
the DataFlash log like an investigator and builds the timeline: the first anomaly, the
saturated motor, the lost yaw, the crash check, the impact, the disarm, each with its
time after the fault and the log message that shows it.

Part 2 (model). Ingenuity's Flight 6 anomaly in a deliberately simple form: a helicopter
holds its horizontal position with a camera that sees ground features. A tilted camera
sees the ground shifted by h tan(theta), so the navigation filter removes that shift with
the attitude AT THE IMAGE'S TIME. If the image carries the wrong time stamp (one frame
off), the filter uses the wrong attitude and sees a "phantom" position error of about
h x (tilt rate) x (time error) whenever the vehicle tilts. That error steers the
controller, which tilts the vehicle, which makes more phantom error: a loop. This is a
teaching model with made-up (ASSUMED) gains and a 30 frames/s camera, not JPL's design.

    nice -n 15 tools/sitl/venv/bin/python labs/ch40/crash_lab.py           # both parts
    nice -n 15 tools/sitl/venv/bin/python labs/ch40/crash_lab.py --model   # part 2 only

Writes results/crash.json and results/crash_series.npz.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
LOGDIR = HERE.parents[1] / "tools" / "sitl" / "run-ch40" / "crash"
G_MARS = 3.71                                 # m/s/s


# ---------------------------------------------------------------- part 1: SITL crash
def fly_crash():
    sys.path.insert(0, str(HERE))
    import fly40
    f = fly40.Flight("crash")
    try:
        f.start()
        f.ready()
        f.takeoff(20.0)
        f.mark("hover 20 m")
        f.run_for(10.0)
        f.mark("motor 1 fails")
        f.set(SIM_ENGINE_FAIL=1, SIM_ENGINE_MUL=0.0)
        if not f.run_until(lambda s: not s["armed"], 8.0):
            # still armed 8 s after the fault: the pilot's emergency stop (here a forced
            # disarm from the ground station, MAV_CMD_COMPONENT_ARM_DISARM 0, 21196)
            f.mark("pilot: emergency stop")
            f.command(fly40.MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
            f.run_until(lambda s: not s["armed"], 10.0)
        f.mark("disarmed" if not f.s["armed"] else "timeout")
        f.run_for(1.0)
    finally:
        f.stop()
    LOGDIR.mkdir(parents=True, exist_ok=True)
    f.keep_log(LOGDIR / "crash.BIN")
    return f.marks


def first(t, cond, after):
    i = np.nonzero(cond & (t >= after))[0]
    return float(t[i[0]]) if len(i) else None


def investigate(marks):
    sys.path.insert(0, str(HERE))
    import logread
    L = logread.read(LOGDIR / "crash.BIN")
    t_fault = dict((b, a) for a, b in marks)["motor 1 fails"]
    # the log's clock and the MAVLink clock are the same autopilot clock (seconds since boot)
    r, a, o, ct, imu = L["RATE"], L["ATT"], L["RCOU"], L["CTUN"], L["IMU"]
    att_err = np.maximum(np.abs(a["Roll"] - a["DesRoll"]), np.abs(a["Pitch"] - a["DesPitch"]))
    acc = np.sqrt(imu["AccX"] ** 2 + imu["AccY"] ** 2 + imu["AccZ"] ** 2)
    ev = [(t, k, x) for t, k, x in L.events if t >= t_fault - 0.5]
    m = dict((b, a) for a, b in marks)
    stop = m.get("pilot: emergency stop")
    hit = [t for t, k, x in ev if "Hit ground" in x]
    disarm = [t for t, k, x in ev if x.startswith("Disarming")]
    errs = [(t, x) for t, k, x in ev if k == "ERR"]
    tl = [("fault injected (motor 1 stops)", t_fault),
          ("output 1 at full (>= 1,950 us)", first(o["t"], o["C1"] >= 1950, t_fault)),
          ("yaw rate over 90 deg/s", first(r["t"], np.abs(r["Y"]) > 90, t_fault)),
          ("attitude error over 10 deg", first(a["t"], att_err > 10, t_fault)),
          ("attitude error over 30 deg", first(a["t"], att_err > 30, t_fault)),
          ("sinking faster than 3 m/s", first(ct["t"], ct["CRt"] < -3, t_fault))]
    tl += [(x, t) for t, x in errs if stop is None or t <= stop + 1.0]
    tl += [("impact (simulator: hit the ground)", hit[0] if hit else None),
           ("IMU over 3 g (impact)", first(imu["t"], acc > 3 * 9.81, t_fault + 0.3)),
           ("pilot: emergency stop", stop),
           ("disarmed", disarm[0] if disarm else None)]
    tl = sorted([(x, round(t - t_fault, 2)) for x, t in tl if t is not None],
                key=lambda p: p[1])
    w = (ct["t"] >= t_fault - 3) & (ct["t"] <= t_fault + 12)
    alt0 = float(np.mean(ct["Alt"][(ct["t"] > t_fault - 3) & (ct["t"] < t_fault)]))
    out = dict(t_fault=t_fault, timeline=tl, alt_before=round(alt0, 1),
               hit_speed=[x for t, k, x in ev if "Hit ground" in x][:1],
               texts=[(round(t - t_fault, 2), x) for t, k, x in ev if k == "MSG"][:20])
    ser = dict(ct_t=ct["t"][w] - t_fault, alt=ct["Alt"][w], crt=ct["CRt"][w])
    wa = (a["t"] >= t_fault - 3) & (a["t"] <= t_fault + 12)
    ser.update(att_t=a["t"][wa] - t_fault, roll=a["Roll"][wa], pitch=a["Pitch"][wa],
               droll=a["DesRoll"][wa], dpitch=a["DesPitch"][wa])
    wo = (o["t"] >= t_fault - 3) & (o["t"] <= t_fault + 12)
    ser.update(out_t=o["t"][wo] - t_fault,
               outs=np.vstack([o[f"C{i}"][wo] for i in range(1, 5)]))
    wr = (r["t"] >= t_fault - 3) & (r["t"] <= t_fault + 12)
    ser.update(rate_t=r["t"][wr] - t_fault, yaw_rate=r["Y"][wr])
    return out, ser


# ---------------------------------------------------------------- part 2: the model
def profile(t, dist=40.0, vmax=4.0, acc=1.0):
    """Position and speed along a trapezoid: accelerate, cruise, brake (1 m/s/s)."""
    ta = vmax / acc
    tc = (dist - vmax * ta) / vmax
    if t < ta:
        return 0.5 * acc * t * t, acc * t
    if t < ta + tc:
        return 0.5 * vmax * ta + vmax * (t - ta), vmax
    if t < 2 * ta + tc:
        u = t - ta - tc
        return 0.5 * vmax * ta + vmax * tc + vmax * u - 0.5 * acc * u * u, vmax - acc * u
    return dist, 0.0


def timing_model(frames_off=0, h=10.0, t_fault=8.0, t_cam_off=1e9, T=40.0, fps=30.0,
                 tau=0.12, kp=0.8, kv=2.5, l1=0.25, l2=0.6, bias=0.01, seed=1):
    """One horizontal axis of a hovering helicopter on Mars. Returns rows
    (t, true position, true velocity, tilt deg, estimated position, estimated velocity).
    frames_off: how many frames wrong the image time stamps are after t_fault.
    t_cam_off:  from this time the filter ignores the camera (Ingenuity's final descent).
    bias:       accelerometer bias, m/s/s: what makes the IMU alone drift."""
    dt = 0.002
    n = int(T / dt)
    rng = np.random.default_rng(seed)
    p = v = th = ph = vh = 0.0
    hist_th, hist_p = np.zeros(n), np.zeros(n)
    out = np.zeros((n, 6))
    lag = int(round(1 / fps / dt))                       # steps in one frame
    next_frame = 0.0
    for k in range(n):
        t = k * dt
        pref, vff = profile(t)                           # 40 m at up to 4 m/s, then hold
        vcmd = vff + kp * (pref - ph)
        thc = np.clip(kv * (vcmd - vh) / G_MARS, -np.radians(20), np.radians(20))
        th += (thc - th) / tau * dt                      # attitude loop: first order
        v += (G_MARS * np.tan(th) - 0.05 * v) * dt
        p += v * dt
        vh += (G_MARS * np.tan(th) - 0.05 * vh + bias) * dt   # the IMU's prediction
        ph += vh * dt
        hist_th[k], hist_p[k] = th, ph
        if t >= next_frame and t < t_cam_off:
            next_frame += 1 / fps
            z = p + h * np.tan(th) + rng.normal(0, 0.02)     # what the camera sees
            j = k - (frames_off * lag if t >= t_fault else 0)  # the time the stamp claims
            j = max(j, 0)
            y = (z - h * np.tan(hist_th[j])) - hist_p[j]     # innovation
            ph += l1 * y
            vh += l2 * y
        out[k] = (t, p, v, np.degrees(th), ph, vh)
    return out


def model_runs():
    runs = {}
    runs["right"] = timing_model(0)
    runs["wrong"] = timing_model(1)
    runs["wrong_then_off"] = timing_model(1, t_cam_off=30.0)
    sweep = []
    for h in (5.0, 10.0, 20.0):
        for fo in (0, 1, 2):
            o = timing_model(fo, h=h)
            w = (o[:, 0] > 20) & (o[:, 0] < 30)
            sweep.append(dict(h=h, frames_off=fo, ms_off=round(1000 * fo / 30, 1),
                              tilt_std=round(float(np.std(o[w, 3])), 2),
                              tilt_max=round(float(np.max(np.abs(o[w, 3]))), 1)))
    soft = timing_model(1, kp=0.5, kv=1.2, l1=0.15, l2=0.3)
    w = (soft[:, 0] > 20) & (soft[:, 0] < 30)
    res = {}
    for k, o in runs.items():
        w1 = (o[:, 0] > 20) & (o[:, 0] < 30)
        w2 = (o[:, 0] > 34) & (o[:, 0] < 40)
        x = o[w1, 3] - np.mean(o[w1, 3])
        sp = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        fr = np.fft.rfftfreq(len(x), o[1, 0] - o[0, 0])
        res[k] = dict(osc_hz=round(float(fr[1:][np.argmax(sp[1:])]), 2),
                      tilt_std_hold=round(float(np.std(o[w1, 3])), 2),
                      tilt_max_hold=round(float(np.max(np.abs(o[w1, 3]))), 1),
                      tilt_std_end=round(float(np.std(o[w2, 3])), 2),
                      pos_err_end=round(float(abs(o[-1, 1] - 40.0)), 2))
    res["soft_gains_wrong"] = dict(tilt_std_hold=round(float(np.std(soft[w, 3])), 2),
                                   tilt_max_hold=round(float(np.max(np.abs(soft[w, 3]))), 1))
    return res, sweep, runs


def main():
    RES.mkdir(exist_ok=True)
    out, ser = {}, {}
    if "--model" not in sys.argv:
        marks = fly_crash()
        out["sitl"], s = investigate(marks)
        out["sitl"]["marks"] = marks
        ser.update({f"sitl__{k}": v for k, v in s.items()})
        for x, t in out["sitl"]["timeline"]:
            print(f"  {t:+7.2f} s  {x}")
    elif (RES / "crash.json").exists():
        old = json.loads((RES / "crash.json").read_text())
        out["sitl"] = old.get("sitl")
        z = np.load(RES / "crash_series.npz")
        ser.update({k: z[k] for k in z.files if k.startswith("sitl__")})
    res, sweep, runs = model_runs()
    out["model"] = dict(results=res, sweep=sweep, fps=30, g=G_MARS,
                        gains=dict(kp=0.8, kv=2.5, l1=0.25, l2=0.6, tau=0.12))
    for k, o in runs.items():
        ser[f"model__{k}"] = o[::25]                   # every 50 ms
    print(json.dumps(res, indent=1))
    for s in sweep:
        print(s)
    (RES / "crash.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "crash_series.npz", **ser)


if __name__ == "__main__":
    main()
