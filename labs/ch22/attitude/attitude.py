"""Lab 22.1: attitude estimators on RD-2's flight log (book Sections 22.2 and 22.10).

    python labs/ch22/attitude/attitude.py        # about 1 minute; needs results/flightlog.npz

Runs five ways of finding roll, pitch and yaw from the log's IMU and compass, and compares
each with the truth:
  gyro only        integrate the gyro (drifts with the bias)
  accel + compass  tilt from gravity, heading from the field (noisy; wrong when accelerating)
  complementary    gyro for fast changes, accel/compass for slow ones (time constant tau)
  Mahony           the "explicit complementary filter": PI correction of the gyro
  Madgwick         gradient-descent correction (beta), with gyro-bias drift (zeta)
Saves results/attitude.npz (the estimates) and results/attitude.json (the numbers).
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import est as E  # noqa: E402

RL = E.RL
AIR = (6.0, 66.0)          # the airborne part of the flight, s


# --- measurements -> angles ----------------------------------------------------------
def accel_tilt(a):
    """Roll and pitch from an accelerometer at rest (FRD: it reads (0, 0, -g) when level)."""
    roll = math.atan2(-a[1], -a[2])
    pitch = math.atan2(a[0], math.hypot(a[1], a[2]))
    return roll, pitch


def mag_heading(m, roll, pitch, dec=math.radians(E.MAG_DEC)):
    """True heading from a compass reading, tilt-compensated with roll and pitch."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    # rotate the body field back to a level frame (undo roll, then pitch)
    mx = m[0] * cp + m[1] * sr * sp + m[2] * cr * sp
    my = m[1] * cr - m[2] * sr
    return math.atan2(-my, mx) + dec


def euler_rates(roll, pitch, w):
    """Z-Y-X Euler angle rates from body rates (Chapter 4)."""
    cr, sr, tp, cp = math.cos(roll), math.sin(roll), math.tan(pitch), math.cos(pitch)
    return np.array([w[0] + (w[1] * sr + w[2] * cr) * tp,
                     w[1] * cr - w[2] * sr,
                     (w[1] * sr + w[2] * cr) / cp])


class Stream:
    """Hands out the slower sensors' samples as the IMU time passes them."""
    def __init__(self, t, x):
        self.t, self.x, self.i = t, x, 0

    def new(self, now):
        out = None
        while self.i < len(self.t) and self.t[self.i] <= now + 1e-9:
            out = self.x[self.i]
            self.i += 1
        return out


# --- the estimators ----------------------------------------------------------------
def gyro_only(L, q0):
    q, out = q0.copy(), []
    dt = 1.0 / E.IMU_HZ
    for g in L["gyro"]:
        out.append(q)
        q = RL.q_integrate(q, g, dt)
    return np.array(out)


def accel_mag(L):
    mag = Stream(L["mag_t"], L["mag"])
    m, out = L["mag"][0], []
    for t, a in zip(L["t"], L["acc"]):
        mm = mag.new(t)
        m = m if mm is None else mm
        r, p = accel_tilt(a)
        out.append(RL.euler_to_q(r, p, mag_heading(m, r, p)))
    return np.array(out)


def complementary(L, tau=1.0, tau_yaw=3.0):
    """alpha = tau / (tau + dt): the gyro path is high-passed, the accel path low-passed."""
    dt = 1.0 / E.IMU_HZ
    al, aly = tau / (tau + dt), tau_yaw / (tau_yaw + dt)
    mag = Stream(L["mag_t"], L["mag"])
    r, p = accel_tilt(L["acc"][0])
    y = mag_heading(L["mag"][0], r, p)
    out = []
    for t, g, a in zip(L["t"], L["gyro"], L["acc"]):
        out.append(RL.euler_to_q(r, p, y))
        d = euler_rates(r, p, g) * dt
        ra, pa = accel_tilt(a)
        r = al * (r + d[0]) + (1 - al) * ra
        p = al * (p + d[1]) + (1 - al) * pa
        y = y + d[2]
        mm = mag.new(t)
        if mm is not None:                       # compass at 50 Hz: correct the heading
            k = (1 - aly) * E.IMU_HZ / E.MAG_HZ
            y = y + k * E.wrap_pi(mag_heading(mm, r, p) - y)
        y = E.wrap_pi(y)
    return np.array(out)


class Mahony:
    """Mahony, Hamel and Pflimlin (2008), 'explicit complementary filter', with compass.

    The error is the cross product of measured and predicted directions (gravity and the
    horizontal field); kp turns it into a rate correction, ki into a gyro-bias estimate."""
    def __init__(self, q0, kp=0.5, ki=0.05):
        self.q, self.kp, self.ki = q0.copy(), kp, ki
        self.bias = np.zeros(3)                  # gyro bias estimate (rad/s)

    def step(self, g, a, m, dt):
        q = self.q
        R = RL.q_to_dcm(q)
        e = np.zeros(3)
        an = -a / np.linalg.norm(a)              # measured "down" in body axes
        e += np.cross(an, R[2, :])               # x predicted down (third row of R)
        if m is not None:
            h = R @ m                            # field in NED; keep its horizontal direction
            ref = np.array([math.hypot(h[0], h[1]), 0.0, h[2]])
            mn = m / np.linalg.norm(m)
            pred = R.T @ (ref / np.linalg.norm(ref))
            ew = np.cross(mn, pred)
            e += R[2, :] * (R[2, :] @ ew)        # use the compass for heading only
        self.bias -= self.ki * e * dt
        w = g - self.bias + self.kp * e
        self.q = RL.q_integrate(q, w, dt)
        return self.q


class Madgwick:
    """Madgwick (2010), MARG version: gradient descent on the gravity and field errors.

    Our quaternion rotates body to NED, so gravity's direction in body axes is
    R^T [0, 0, 1] = minus the normalised accelerometer reading."""
    def __init__(self, q0, beta=0.04, zeta=0.002):
        self.q, self.beta, self.zeta = q0.copy(), beta, zeta
        self.bias = np.zeros(3)

    def step(self, g, a, m, dt):
        w0, x, y, z = self.q
        d = -a / np.linalg.norm(a)
        f = [2 * (x * z - w0 * y) - d[0],
             2 * (w0 * x + y * z) - d[1],
             2 * (0.5 - x * x - y * y) - d[2]]
        J = [[-2 * y, 2 * z, -2 * w0, 2 * x],
             [2 * x, 2 * w0, 2 * z, 2 * y],
             [0.0, -4 * x, -4 * y, 0.0]]
        if m is not None:
            mn = m / np.linalg.norm(m)
            h = RL.q_to_dcm(self.q) @ mn
            bx, bz = math.hypot(h[0], h[1]), h[2]
            f += [2 * bx * (0.5 - y * y - z * z) + 2 * bz * (x * z - w0 * y) - mn[0],
                  2 * bx * (x * y - w0 * z) + 2 * bz * (w0 * x + y * z) - mn[1],
                  2 * bx * (w0 * y + x * z) + 2 * bz * (0.5 - x * x - y * y) - mn[2]]
            J += [[-2 * bz * y, 2 * bz * z, -4 * bx * y - 2 * bz * w0, -4 * bx * z + 2 * bz * x],
                  [-2 * bx * z + 2 * bz * x, 2 * bx * y + 2 * bz * w0,
                   2 * bx * x + 2 * bz * z, -2 * bx * w0 + 2 * bz * y],
                  [2 * bx * y, 2 * bx * z - 4 * bz * x, 2 * bx * w0 - 4 * bz * y, 2 * bx * x]]
        grad = np.array(J).T @ np.array(f)
        n = np.linalg.norm(grad)
        if n > 0:
            grad /= n
        # gyro-bias drift: the rate error implied by the gradient step (Madgwick's zeta)
        werr = 2 * RL.q_mul(RL.q_conj(self.q), grad)[1:]
        self.bias += self.zeta * werr * dt
        qdot = 0.5 * RL.q_mul(self.q, np.r_[0.0, g - self.bias]) - self.beta * grad
        self.q = RL.q_normalize(self.q + qdot * dt)
        return self.q


def run_filter(L, filt):
    mag = Stream(L["mag_t"], L["mag"])
    dt, out = 1.0 / E.IMU_HZ, []
    for t, g, a in zip(L["t"], L["gyro"], L["acc"]):
        out.append(filt.q.copy())
        filt.step(g, a, mag.new(t), dt)
    return np.array(out)


def errors(L, Q):
    te = np.array([E.q_err_deg(qe, qt) for qe, qt in zip(Q, L["q"])])
    return te[:, 0], te[:, 1]


def summary(L, tilt, yaw):
    t = L["t"]
    air = (t >= AIR[0]) & (t <= AIR[1])
    acc_h = np.linalg.norm(np.gradient(L["v"][:, :2], t, axis=0), axis=1)
    hard = air & (acc_h > 1.5)
    calm = air & (acc_h < 0.3)
    return dict(tilt_rms=E.rms(tilt[air]), tilt_max=float(np.max(tilt[air])),
                yaw_rms=E.rms(yaw[air]), yaw_max=float(np.max(np.abs(yaw[air]))),
                tilt_rms_accel=E.rms(tilt[hard]), tilt_rms_calm=E.rms(tilt[calm]),
                tilt_end=float(tilt[air][-1]), yaw_end=float(yaw[air][-1]))


def tau_sweep(L, taus):
    out = []
    for tau in taus:
        tilt, _ = errors(L, complementary(L, tau))
        air = (L["t"] >= AIR[0]) & (L["t"] <= AIR[1])
        out.append(E.rms(tilt[air]))
    return np.array(out)


def main():
    t0 = time.time()
    L = dict(np.load(E.RESULTS / "flightlog.npz"))
    q0 = L["q"][0]                       # start from the true attitude (on the ground)
    runs = {
        "gyro": gyro_only(L, q0),
        "accmag": accel_mag(L),
        "comp": complementary(L, 1.0),
        "mahony": run_filter(L, Mahony(q0)),
        "madgwick": run_filter(L, Madgwick(q0)),
    }
    res, arrays = {}, {}
    for k, Q in runs.items():
        tilt, yaw = errors(L, Q)
        res[k] = summary(L, tilt, yaw)
        arrays[k + "_tilt"], arrays[k + "_yaw"] = tilt, yaw
        arrays[k + "_eul"] = np.array([E.euler_deg(q) for q in Q[::4]])
    mah = Mahony(q0)
    bias_hist = []
    mag = Stream(L["mag_t"], L["mag"])
    for t, g, a in zip(L["t"], L["gyro"], L["acc"]):
        mah.step(g, a, mag.new(t), 1 / E.IMU_HZ)
        bias_hist.append(mah.bias.copy())
    taus = np.array([0.05, 0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0, 5.0, 10.0])
    sweep = tau_sweep(L, taus)
    np.savez_compressed(E.RESULTS / "attitude.npz", t=L["t"], true_eul=np.array(
        [E.euler_deg(q) for q in L["q"][::4]]), t4=L["t"][::4],
        mahony_bias=np.array(bias_hist)[::4], true_bias=L["bg"][::4],
        taus=taus, tau_rms=sweep, **arrays)
    res["tau_sweep"] = dict(zip([f"{x:g}" for x in taus], sweep.tolist()))
    res["tau_best"] = float(taus[int(np.argmin(sweep))])
    res["mahony_bias_end_dps"] = np.degrees(np.array(bias_hist)[-1]).tolist()
    res["true_bias_end_dps"] = np.degrees(L["bg"][-1]).tolist()
    (E.RESULTS / "attitude.json").write_text(json.dumps(res, indent=1))
    print(f"{'method':10s} {'tilt rms':>9s} {'max':>6s} {'accel':>6s} {'calm':>6s} "
          f"{'yaw rms':>8s} {'max':>6s}   (deg, airborne {AIR[0]:.0f}-{AIR[1]:.0f} s)")
    for k in runs:
        r = res[k]
        print(f"{k:10s} {r['tilt_rms']:9.2f} {r['tilt_max']:6.2f} {r['tilt_rms_accel']:6.2f} "
              f"{r['tilt_rms_calm']:6.2f} {r['yaw_rms']:8.2f} {r['yaw_max']:6.2f}")
    print("complementary tau sweep:", "  ".join(f"{a:g}s {b:.2f}" for a, b in zip(taus, sweep)))
    print("Mahony bias at end (deg/s):", np.round(res["mahony_bias_end_dps"], 3),
          " truth:", np.round(res["true_bias_end_dps"], 3))
    print(f"({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
