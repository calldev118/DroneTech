"""Make the "flight log" that Labs 22.1 to 22.3 estimate from (book Section 22.10).

    python labs/ch22/flightlog/make_log.py        # about 1 minute

RD-2 v3 flies a 75 s mission in Chapter 20's simulator (quadsim, with gusty 5 m/s wind):
5 s on the ground, take-off to 10 m, a 20 m square with a 90 degree yaw turn at each
corner, a diagonal climb to 15 m, return and landing, on smooth minimum-jerk legs. The controller flies on the TRUE
state, as in Chapters 20 and 21, so that the estimators can be judged offline against it.

Then the sensors "record" the flight, with the errors of Chapter 18 (numbers in est.py):
IMU 400 Hz (bias, bias drift, noise, vibration), barometer 50 Hz (noise, slow drift),
GNSS 10 Hz (antenna on its mast, slow and white position errors, velocity noise, data
arriving 120 ms after the moment it describes), compass 50 Hz (noise, calibration residue),
downward LiDAR 20 Hz (slant range to the flat ground, 0.1 to 12 m).
Saves results/flightlog.npz with the truth and every sensor stream.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import est as E  # noqa: E402

sys.path.insert(0, str(E.CH20))
import rd2model as RD  # noqa: E402
from quadsim import model as MD, ctrl as C, sim as S, wind as W  # noqa: E402

WAYPOINTS = [  # (time from, NED position m, yaw deg)
    (0.0, (0.0, 0.0, 0.3), 0.0),          # sit on the ground (set-point below it: idle)
    (5.0, (0.0, 0.0, -10.0), 0.0),        # take off
    (13.0, (20.0, 0.0, -10.0), 0.0),
    (21.0, (20.0, 20.0, -10.0), 90.0),
    (29.0, (0.0, 20.0, -10.0), 180.0),
    (37.0, (0.0, 0.0, -10.0), 270.0),
    (45.0, (30.0, 30.0, -15.0), 45.0),
    (56.0, (0.0, 0.0, -10.0), 0.0),
    (66.0, (0.0, 0.0, 0.3), 0.0),         # land
]
T_END = 75.0
DT = 1.0 / E.IMU_HZ


def setpoint(t):
    """Minimum-jerk legs between the waypoints (each leg lasts until the next waypoint's
    time), like the S-curves of ArduPilot's waypoint navigation: speed and acceleration
    rise and fall smoothly instead of jumping. A leg of 20 m in 8 s peaks at 4.7 m/s and
    1.8 m/s^2."""
    i = max(k for k, w in enumerate(WAYPOINTS) if t >= w[0])
    if i == 0:
        return {"pos": list(WAYPOINTS[0][1]), "yaw": 0.0}
    t0, p0, y0 = WAYPOINTS[i - 1]
    t1, p1, y1 = WAYPOINTS[i]
    t2 = WAYPOINTS[i + 1][0] if i + 1 < len(WAYPOINTS) else T_END
    s = min(1.0, (t - t1) / (0.85 * (t2 - t1)))       # arrive with 15 % of the leg to spare
    b = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    pos = [a + (c - a) * b for a, c in zip(p0, p1)]
    dy = (y1 - y0 + 180.0) % 360.0 - 180.0
    return {"pos": pos, "yaw": math.radians(y0 + dy * b)}


def fly(seed=3):
    P = MD.Params()
    x0 = MD.state0([0.0, 0.0, 0.0], P.n, w_rotor=1500 * RD.RPM2RAD)
    wind = W.Wind(5.0, from_deg=270.0, gusts=True, t_end=T_END + 1, seed=seed)
    sim = S.Sim(P, x0, dt=DT, wind=wind)
    ctrl = C.Cascade(P, rate_hz=E.IMU_HZ)
    return sim.run(T_END, ctrl, setpoint)


def gauss_markov(n, dt, sigma, tau, rng):
    """First-order Gauss-Markov error: correlated over tau, steady rms sigma."""
    a = math.exp(-dt / tau)
    w = sigma * math.sqrt(1 - a * a) * rng.standard_normal(n)
    x = np.empty(n)
    x[0] = sigma * rng.standard_normal()
    for k in range(1, n):
        x[k] = a * x[k - 1] + w[k]
    return x


def record(log, seed=22):
    rng = np.random.default_rng(seed)
    t, p, v, q, w = log["t"], log["p"], log["v"], log["q"], log["w"]
    n = len(t)
    R = np.array([E.RL.q_to_dcm(qq) for qq in q])
    # specific force (what an accelerometer feels), body FRD
    f = log["acc"].copy()
    ground = (p[:, 2] >= -1e-4) & (np.linalg.norm(v, axis=1) < 1e-3)
    for k in np.where(ground)[0]:
        f[k] = R[k].T @ (-E.G_NED)            # standing on the ground: it feels -g
    # --- IMU ---------------------------------------------------------------------
    bg = E.GYRO_BIAS0 + np.cumsum(E.GYRO_RRW * math.sqrt(DT) * rng.standard_normal((n, 3)), 0)
    ba = E.ACC_BIAS0 + np.cumsum(E.ACC_RRW * math.sqrt(DT) * rng.standard_normal((n, 3)), 0)
    sg = math.hypot(E.GYRO_ND * math.sqrt(E.IMU_HZ), E.GYRO_VIB)
    sa = math.hypot(E.ACC_ND * math.sqrt(E.IMU_HZ), E.ACC_VIB)
    gyro = w + bg + sg * rng.standard_normal((n, 3))
    acc = f + ba + sa * rng.standard_normal((n, 3))
    # --- barometer: height above the take-off point ------------------------------------
    kb = np.arange(0, n, int(E.IMU_HZ / E.BARO_HZ))
    drift = gauss_markov(len(kb), 1 / E.BARO_HZ, E.BARO_DRIFT, E.BARO_DRIFT_TAU, rng)
    baro = -p[kb, 2] + drift + E.BARO_NOISE * rng.standard_normal(len(kb))
    # --- GNSS: antenna on the mast; valid at t, arrives GNSS_DELAY later -----------
    kg = np.arange(0, n, int(E.IMU_HZ / E.GNSS_HZ))
    gm = np.column_stack([gauss_markov(len(kg), 1 / E.GNSS_HZ, s, E.GNSS_POS_TAU, rng)
                          for s in E.GNSS_POS_GM])
    ant_p = np.array([p[k] + R[k] @ E.GNSS_ANT for k in kg])
    ant_v = np.array([v[k] + R[k] @ np.cross(w[k], E.GNSS_ANT) for k in kg])
    gnss_p = ant_p + gm + E.GNSS_POS_WHITE * rng.standard_normal((len(kg), 3))
    gnss_v = ant_v + E.GNSS_VEL_NOISE * rng.standard_normal((len(kg), 3))
    # --- compass ---------------------------------------------------------------------
    km = np.arange(0, n, int(E.IMU_HZ / E.MAG_HZ))
    m_e = E.mag_earth()
    mag = np.array([R[k].T @ m_e for k in km]) + E.MAG_RESID \
        + E.MAG_NOISE * rng.standard_normal((len(km), 3))
    # --- downward LiDAR (TFmini-S class, R102): slant range to flat ground, 20 Hz ------
    kr = np.arange(0, n, int(E.IMU_HZ / E.RNG_HZ))
    slant = -p[kr, 2] / np.maximum(R[kr, 2, 2], 0.3)     # height / (cos roll cos pitch)
    rng_m = slant + E.RNG_NOISE * rng.standard_normal(len(kr))
    ok = (rng_m > E.RNG_MIN) & (rng_m < E.RNG_MAX)
    return dict(
        rng_t=t[kr][ok], rng=rng_m[ok],
        t=t, p=p, v=v, q=q, w=w, f=f, bg=bg, ba=ba, wind=log["wind"], u=log["u"],
        imu_t=t, gyro=gyro, acc=acc,
        baro_t=t[kb], baro=baro, baro_drift=drift,
        gnss_t=t[kg], gnss_arrive=t[kg] + E.GNSS_DELAY, gnss_p=gnss_p, gnss_v=gnss_v,
        gnss_err=gm,
        mag_t=t[km], mag=mag, mag_earth=m_e)


def main():
    t0 = time.time()
    log = fly()
    out = record(log)
    E.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(E.RESULTS / "flightlog.npz", **out)
    eul = np.array([E.euler_deg(q) for q in out["q"]])
    sp = np.linalg.norm(out["v"][:, :2], axis=1)
    acc_h = np.linalg.norm(np.gradient(out["v"][:, :2], out["t"], axis=0), axis=1)
    print(f"flight {out['t'][-1]:.1f} s, {len(out['t'])} IMU samples, {len(out['baro'])} baro, "
          f"{len(out['gnss_t'])} GNSS, {len(out['mag'])} compass ({time.time() - t0:.0f} s)")
    print(f"max tilt {np.max(np.hypot(eul[:, 0], eul[:, 1])):.1f} deg, max speed {sp.max():.2f} m/s,"
          f" max horizontal accel {acc_h.max():.2f} m/s^2, top {-out['p'][:, 2].min():.2f} m")


if __name__ == "__main__":
    main()
