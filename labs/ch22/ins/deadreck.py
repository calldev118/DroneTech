"""Strapdown INS and dead reckoning (book Section 22.5).

    python labs/ch22/ins/deadreck.py          # a few seconds; needs flightlog.npz, ekf_nominal.npz

First a bench test: the IMU lies still and level, and its readings are integrated for 60 s,
raw and with 90 % of the biases removed. Then a flight: at 30 s into the flight log, RD-2
"loses" GNSS and must navigate on its IMU alone. Starting
from the true position, velocity and attitude, the program integrates the strapdown
equations (Chapter 4's quaternion update, then rotate the specific force to NED, add
gravity, integrate twice) for 30 s:
  raw        with the IMU exactly as logged (biases and all)
  corrected  after subtracting the biases the EKF had learned by 30 s (ekf_nominal.npz)
and compares the position error with the textbook growth laws:
  accelerometer bias b     ->  b t^2 / 2
  tilt error d             ->  g d t^2 / 2
  gyro bias w              ->  g w t^3 / 6
Also prints how far IMUs of three grades drift in 1 min and 10 min (Table 22.x).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import est as E  # noqa: E402

RL = E.RL
T_LOSS, SPAN = 30.0, 30.0


def strapdown(q, v, p, gyro, acc, dt, bg=np.zeros(3), ba=np.zeros(3)):
    """Integrate IMU samples from (q, v, p). Returns arrays of positions and attitudes."""
    P, Q = [], []
    for g, a in zip(gyro, acc):
        P.append(p.copy())
        Q.append(q.copy())
        R = RL.q_to_dcm(q)
        acc_n = R @ (a - ba) + E.G_NED          # specific force to NED, plus gravity
        p = p + v * dt + 0.5 * acc_n * dt * dt
        v = v + acc_n * dt
        q = RL.q_integrate(q, g - bg, dt)
    return np.array(P), np.array(Q)


def growth(t, b_acc=0.0, tilt=0.0, w_gyro=0.0):
    """Size of the error if all three terms pointed the same way (an upper bound)."""
    return 0.5 * b_acc * t ** 2 + 0.5 * E.G * tilt * t ** 2 + E.G * w_gyro * t ** 3 / 6


def growth_vec(t, ba, bg):
    """North and east error of a level, still IMU with biases ba (m/s^2) and bg (rad/s),
    body = NED. The tilt error grows as -bg t; gravity seen through it is a false
    horizontal acceleration (g bg_y t, -g bg_x t), which integrates twice to g t^3 / 6."""
    t = np.asarray(t, float)
    n = 0.5 * ba[0] * t ** 2 + E.G * bg[1] * t ** 3 / 6
    e = 0.5 * ba[1] * t ** 2 - E.G * bg[0] * t ** 3 / 6
    return np.hypot(n, e)


GRADES = {  # (gyro bias deg/h, accel bias micro-g): typical figures, ASSUMED for comparison
    "consumer MEMS (RD-2, uncorrected)": (0.4 * 3600, 10200.0),   # 0.4 deg/s, 0.1 m/s^2
    "consumer MEMS, biases learned": (36.0, 1000.0),
    "tactical (fibre-optic gyro)": (1.0, 100.0),
    "navigation (ring-laser gyro)": (0.01, 25.0),
}


OMEGA_E = 7.292115e-5                     # Earth's rotation rate, rad/s (WGS 84)


def bench(seconds=60.0, frac_left=1.0, seed=7):
    """RD-2's IMU lying level on a table in Delhi, nose north, for `seconds`. It feels the
    Earth's rotation and gravity, plus its biases (times frac_left: 1 = raw, 0.1 = what is
    left after learning 90 % of them) and its datasheet noise. Integrating from the truth
    gives the pure dead-reckoning error, with no vibration and no manoeuvres."""
    rng = np.random.default_rng(seed)
    dt = 1.0 / E.IMU_HZ
    n = int(seconds / dt)
    lat = math.radians(E.HOME["lat"])
    w_ie = OMEGA_E * np.array([math.cos(lat), 0.0, -math.sin(lat)])     # NED = body here
    gyro = w_ie + frac_left * E.GYRO_BIAS0 + E.GYRO_ND * math.sqrt(E.IMU_HZ) * rng.standard_normal((n, 3))
    acc = -E.G_NED + frac_left * E.ACC_BIAS0 + E.ACC_ND * math.sqrt(E.IMU_HZ) * rng.standard_normal((n, 3))
    P, Q = strapdown(np.array([1.0, 0, 0, 0]), np.zeros(3), np.zeros(3), gyro, acc, dt)
    t = np.arange(n) * dt
    err = np.linalg.norm(P[:, :2], axis=1)
    pred = growth_vec(t, frac_left * E.ACC_BIAS0, frac_left * E.GYRO_BIAS0)
    return t, err, pred


def main():
    tb, e_raw, p_raw = bench()
    _, e_lrn, p_lrn = bench(frac_left=0.1)
    bres = {f"raw_{s}s": float(e_raw[int(s * E.IMU_HZ) - 1]) for s in (5, 10, 30, 60)}
    bres.update({f"raw_pred_{s}s": float(p_raw[int(s * E.IMU_HZ) - 1]) for s in (5, 10, 30, 60)})
    bres.update({f"learned_{s}s": float(e_lrn[int(s * E.IMU_HZ) - 1]) for s in (5, 10, 30, 60)})
    bres.update({f"learned_pred_{s}s": float(p_lrn[int(s * E.IMU_HZ) - 1]) for s in (5, 10, 30, 60)})
    print("bench (still, level):", "  ".join(f"{k} {v:.2f}" for k, v in bres.items()))
    L = dict(np.load(E.RESULTS / "flightlog.npz"))
    K = dict(np.load(E.RESULTS / "ekf_nominal.npz"))
    dt = 1.0 / E.IMU_HZ
    k0 = int(round(T_LOSS / dt))
    k1 = k0 + int(round(SPAN / dt))
    t = L["t"][k0:k1] - T_LOSS
    q0, v0, p0 = L["q"][k0], L["v"][k0], L["p"][k0]
    j = int(np.searchsorted(K["th"], T_LOSS))
    bg_est, ba_est = K["bg"][j], K["ba"][j]
    out = {}
    for name, bg, ba in (("raw", np.zeros(3), np.zeros(3)), ("corrected", bg_est, ba_est)):
        P, Q = strapdown(q0, v0, p0, L["gyro"][k0:k1], L["acc"][k0:k1], dt, bg, ba)
        err = np.linalg.norm(P[:, :2] - L["p"][k0:k1, :2], axis=1)
        tilt = np.array([E.q_err_deg(a, b)[0] for a, b in zip(Q[::40], L["q"][k0:k1:40])])
        out[name] = dict(err=err, tilt=tilt)
    # textbook prediction with the log's true residual errors at 30 s (horizontal part)
    R0 = RL.q_to_dcm(q0)
    for name, bg, ba in (("raw", np.zeros(3), np.zeros(3)), ("corrected", bg_est, ba_est)):
        dba = R0 @ (L["ba"][k0] - ba)
        dbg = R0 @ (L["bg"][k0] - bg)
        pred = growth(t, np.hypot(dba[0], dba[1]), 0.0, np.hypot(dbg[0], dbg[1]))
        out[name]["pred"] = pred
        out[name]["dba"] = float(np.hypot(dba[0], dba[1]))
        out[name]["dbg_dps"] = float(math.degrees(np.hypot(dbg[0], dbg[1])))
    res = {"bench": bres, "bias_est_dps": np.degrees(bg_est).tolist(), "bias_true_dps": np.degrees(L["bg"][k0]).tolist(),
           "ba_est": ba_est.tolist(), "ba_true": L["ba"][k0].tolist()}
    for name in ("raw", "corrected"):
        o = out[name]
        res[name] = {f"err_{s}s": float(o["err"][int(s / dt) - 1]) for s in (5, 10, 20, 30)}
        res[name].update({f"pred_{s}s": float(o["pred"][int(s / dt) - 1]) for s in (5, 10, 20, 30)})
        res[name]["tilt_30s_deg"] = float(o["tilt"][-1])
        res[name]["horiz_ba"] = o["dba"]
        res[name]["horiz_bg_dps"] = o["dbg_dps"]
    res["grades"] = {}
    for g, (wb, ab) in GRADES.items():
        w = math.radians(wb / 3600)
        a = ab * 1e-6 * E.G
        res["grades"][g] = {f"{s}s": growth(s, a, 0.0, w) for s in (10, 60, 600)}
    np.savez_compressed(E.RESULTS / "deadreck.npz", tb=tb[::40], b_raw=e_raw[::40],
                        b_raw_pred=p_raw[::40], b_lrn=e_lrn[::40], b_lrn_pred=p_lrn[::40],
                        t=t, raw_err=out["raw"]["err"],
                        cor_err=out["corrected"]["err"], raw_pred=out["raw"]["pred"],
                        cor_pred=out["corrected"]["pred"])
    (E.RESULTS / "deadreck.json").write_text(json.dumps(res, indent=1))
    for name in ("raw", "corrected"):
        r = res[name]
        print(f"{name:10s} error  " + "  ".join(f"{s}s {r[f'err_{s}s']:7.2f} m" for s in (5, 10, 20, 30))
              + f" | tilt at 30 s {r['tilt_30s_deg']:.2f} deg")
        print(f"{'':10s} theory " + "  ".join(f"{s}s {r[f'pred_{s}s']:7.2f} m" for s in (5, 10, 20, 30))
              + f" | horizontal accel bias {r['horiz_ba']:.3f} m/s^2, gyro bias {r['horiz_bg_dps']:.3f} deg/s")
    print("EKF biases at 30 s (deg/s):", np.round(res["bias_est_dps"], 3), "truth", np.round(res["bias_true_dps"], 3))
    print("              (m/s^2):", np.round(res["ba_est"], 3), "truth", np.round(res["ba_true"], 3))
    for g, d in res["grades"].items():
        print(f"  {g:36s} " + "  ".join(f"{k} {v:10.1f} m" for k, v in d.items()))


if __name__ == "__main__":
    main()
