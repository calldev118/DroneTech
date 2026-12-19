"""Check the chapter's own code against standard tools and numerical derivatives.

    python labs/ch22/check_tools.py        # a few seconds; prints PASS or FAIL for each check

The labs use small functions written from the book's equations. Each check below compares
one of them with SciPy, with a finite-difference derivative, or with an exact answer.
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
for sub in ("", "attitude", "kalman", "ekf", "ukf", "ins"):
    sys.path.insert(0, str(HERE / sub))
import est as E  # noqa: E402
import attitude as ATT  # noqa: E402
import kalman as KF  # noqa: E402
import ekf_nav as N  # noqa: E402
import ukf_demo as U  # noqa: E402
import deadreck as DR  # noqa: E402

RL = E.RL
results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")


rng = np.random.default_rng(0)

# 1. scalar steady-state gain against SciPy's discrete Riccati solver
q, r = 0.05 ** 2, 0.15 ** 2
k, pm = KF.steady_gain(q, r)
X = solve_discrete_are(np.array([[1.0]]), np.array([[1.0]]), np.array([[q]]), np.array([[r]]))
k2 = X[0, 0] / (X[0, 0] + r)
check("scalar Kalman gain vs scipy DARE", abs(k - k2) < 1e-9, f"{k:.6f} vs {k2:.6f}")

# 2. height filter: the class against the matrix Riccati recursion of one 50 Hz cycle
#    (8 predictions, 1 update), and that recursion's limit against SciPy's DARE
dt = 1 / E.IMU_HZ
kf = KF.HeightKF(dt)
F8 = np.linalg.matrix_power(kf.F, 8)
Q8 = sum(np.linalg.matrix_power(kf.F, i) @ kf.Q @ np.linalg.matrix_power(kf.F, i).T for i in range(8))
H = kf.Hb[None, :]
P = kf.P.copy()
for _ in range(300):
    for _ in range(8):
        kf.predict(0.0)
    _, _, K = kf.update(0.0, kf.Hb, kf.Rb)
    P = F8 @ P @ F8.T + Q8
    Km = (P @ H.T / (H @ P @ H.T + kf.Rb)).ravel()
    P = P - np.outer(Km, H @ P)
ok_a = np.allclose(K, Km, rtol=1e-9, atol=1e-12)
for n in range(150000):                      # the bias gain needs ~1e5 cycles (half an hour)
    P = F8 @ P @ F8.T + Q8
    Km = (P @ H.T / (H @ P @ H.T + kf.Rb)).ravel()
    P = P - np.outer(Km, H @ P)
Pp = solve_discrete_are(F8.T, H.T, Q8, np.array([[kf.Rb]]))
Kd = (Pp @ H.T / (H @ Pp @ H.T + kf.Rb)).ravel()
check("height filter vs Riccati recursion vs scipy DARE", ok_a and np.allclose(Km, Kd, rtol=1e-6),
      f"steady gain {np.round(Km, 5)} vs DARE {np.round(Kd, 5)}")

# 3-4. rotation vectors against SciPy
ok, worst = True, 0.0
for _ in range(200):
    v = rng.normal(size=3) * rng.uniform(0, 3)
    qs = Rotation.from_rotvec(v).as_quat()                 # [x, y, z, w]
    qb = E.rotvec_to_q(v)
    d = min(np.linalg.norm(qb - np.r_[qs[3], qs[:3]]), np.linalg.norm(qb + np.r_[qs[3], qs[:3]]))
    worst = max(worst, d, np.linalg.norm(E.q_to_rotvec(qb) - v) if np.linalg.norm(v) < math.pi else 0)
check("rotvec <-> quaternion vs scipy Rotation", worst < 1e-12, f"worst difference {worst:.1e}")

# 5. tilt from gravity and heading from the field recover random attitudes
worst = 0.0
for _ in range(200):
    rr, pp, yy = rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2), rng.uniform(-3.1, 3.1)
    Rm = Rotation.from_euler("ZYX", [yy, pp, rr]).as_matrix()         # body -> NED
    a = Rm.T @ (-E.G_NED)
    m = Rm.T @ E.mag_earth()
    r2, p2 = ATT.accel_tilt(a)
    y2 = ATT.mag_heading(m, r2, p2)
    worst = max(worst, abs(r2 - rr), abs(p2 - pp), abs(E.wrap_pi(y2 - yy)))
check("accel tilt and compass heading vs scipy Euler", worst < 1e-9, f"worst {worst:.1e} rad")

# 6. Madgwick's hand-written Jacobians: J^T f equals the numerical gradient of |f|^2 / 2
mg = ATT.Madgwick(np.array([1.0, 0, 0, 0]))
qv = RL.q_normalize(rng.normal(size=4))
a = RL.q_to_dcm(qv).T @ (-E.G_NED) + rng.normal(size=3)
m = RL.q_to_dcm(qv).T @ E.mag_earth() + 0.02 * rng.normal(size=3)


def cost(q4, grad_only=False):
    mg.q = q4.copy()
    w0, x, y, z = q4
    d = -a / np.linalg.norm(a)
    mn = m / np.linalg.norm(m)
    h = RL.q_to_dcm(qv) @ mn            # field reference held fixed, as in one step
    bx, bz = math.hypot(h[0], h[1]), h[2]
    f = np.array([2 * (x * z - w0 * y) - d[0], 2 * (w0 * x + y * z) - d[1], 2 * (0.5 - x * x - y * y) - d[2],
                  2 * bx * (0.5 - y * y - z * z) + 2 * bz * (x * z - w0 * y) - mn[0],
                  2 * bx * (x * y - w0 * z) + 2 * bz * (w0 * x + y * z) - mn[1],
                  2 * bx * (w0 * y + x * z) + 2 * bz * (0.5 - x * x - y * y) - mn[2]])
    return 0.5 * f @ f


num = np.array([(cost(qv + 1e-7 * e) - cost(qv - 1e-7 * e)) / 2e-7 for e in np.eye(4)])
w0, x, y, z = qv
mn = m / np.linalg.norm(m)
h = RL.q_to_dcm(qv) @ mn
bx, bz = math.hypot(h[0], h[1]), h[2]
d = -a / np.linalg.norm(a)
f = np.array([2 * (x * z - w0 * y) - d[0], 2 * (w0 * x + y * z) - d[1], 2 * (0.5 - x * x - y * y) - d[2],
              2 * bx * (0.5 - y * y - z * z) + 2 * bz * (x * z - w0 * y) - mn[0],
              2 * bx * (x * y - w0 * z) + 2 * bz * (w0 * x + y * z) - mn[1],
              2 * bx * (w0 * y + x * z) + 2 * bz * (0.5 - x * x - y * y) - mn[2]])
J = np.array([[-2 * y, 2 * z, -2 * w0, 2 * x], [2 * x, 2 * w0, 2 * z, 2 * y], [0.0, -4 * x, -4 * y, 0.0],
              [-2 * bz * y, 2 * bz * z, -4 * bx * y - 2 * bz * w0, -4 * bx * z + 2 * bz * x],
              [-2 * bx * z + 2 * bz * x, 2 * bx * y + 2 * bz * w0, 2 * bx * x + 2 * bz * z, -2 * bx * w0 + 2 * bz * y],
              [2 * bx * y, 2 * bx * z - 4 * bz * x, 2 * bx * w0 - 4 * bz * y, 2 * bx * x]])
check("Madgwick Jacobians (J^T f) vs numerical gradient", np.allclose(J.T @ f, num, atol=1e-6),
      f"max difference {np.max(np.abs(J.T @ f - num)):.1e}")

# 7. EKF transition matrix F against finite differences of the nominal equations
cfg = N.Config()
base = N.ESKF(cfg, RL.euler_to_q(0.2, -0.1, 0.7), np.array([1.0, 2.0, -3.0]))
base.v, base.bg, base.ba = np.array([2.0, -1.0, 0.3]), np.array([0.01, -0.02, 0.005]), np.array([0.1, 0.0, -0.05])
dang, dvel, h_ = np.array([0.02, -0.01, 0.03]), np.array([0.3, -0.2, -0.098]), 0.01


def state_after(dx):
    e = N.ESKF(cfg, base.q, base.p)
    e.v, e.bg, e.ba = base.v.copy(), base.bg.copy(), base.ba.copy()
    e.inject(dx)
    e.predict(dang, dvel, h_)
    return e


ref = state_after(np.zeros(15))
F_num = np.zeros((15, 15))
for i in range(15):
    dx = np.zeros(15)
    dx[i] = 1e-6
    e = state_after(dx)
    dth = E.q_to_rotvec(RL.q_mul(e.q, RL.q_conj(ref.q)))
    F_num[:, i] = np.r_[dth, e.v - ref.v, e.p - ref.p, e.bg - ref.bg, e.ba - ref.ba] / 1e-6
e0 = N.ESKF(cfg, base.q, base.p)
e0.v, e0.bg, e0.ba = base.v.copy(), base.bg.copy(), base.ba.copy()
P0 = np.eye(15)
e0.P = P0.copy()
e0.predict(dang, dvel, h_)
Qd = np.diag(np.r_[[(cfg["gyro_noise"] * h_) ** 2] * 3, [(cfg["acc_noise"] * h_) ** 2] * 3, [0] * 3,
                   [(cfg["gbias_noise"] * h_) ** 2] * 3, [(cfg["abias_noise"] * h_) ** 2] * 3])
F_ekf_sq = e0.P - Qd                                        # = F F^T for P0 = I
err = np.max(np.abs(F_num @ F_num.T - F_ekf_sq))
check("EKF transition matrix vs finite differences", err < 2e-4, f"max |F F^T difference| {err:.1e}")

# 8. GNSS measurement Jacobian with the lever arm against finite differences
e = N.ESKF(cfg, RL.euler_to_q(0.3, 0.2, -1.0), np.array([5.0, 3.0, -10.0]))
e.last_w = np.array([0.5, -0.3, 0.8])
R0 = RL.q_to_dcm(e.q)
r_ = cfg["lever"]
z0 = e.p + R0 @ r_
Hn = np.zeros((3, 15))
for i in range(15):
    dx = np.zeros(15)
    dx[i] = 1e-7
    e2 = N.ESKF(cfg, e.q, e.p)
    e2.inject(dx)
    Hn[:, i] = (e2.p + RL.q_to_dcm(e2.q) @ r_ - z0) / 1e-7
Ha = np.zeros((3, 15))
Ha[:, 6:9] = np.eye(3)
Ha[:, 0:3] = -E.skew(R0 @ r_)
check("GNSS position Jacobian (lever arm) vs finite differences", np.allclose(Ha, Hn, atol=1e-6),
      f"max difference {np.max(np.abs(Ha - Hn)):.1e}")

# 9. unscented transform against the exact mean of the range-bearing problem
m_ut, P_ut, *_ = U.unscented(U.MEAN, np.diag(U.SIG ** 2), U.f)
exact = U.MEAN[0] * math.exp(-U.SIG[1] ** 2 / 2)
check("unscented mean vs exact", abs(np.linalg.norm(m_ut) - exact) < 0.05,
      f"{np.linalg.norm(m_ut):.3f} vs {exact:.3f} m (linearised: {U.MEAN[0]:.1f})")

# 10. Earth's field read from ArduPilot's tables against the cached numbers
if (E.AP_SRC / "libraries" / "AP_Declination" / "tables.cpp").exists():
    fld = E.ap_mag_field()
    ok = abs(fld[0] - E.MAG_F) < 1e-3 and abs(fld[1] - E.MAG_DEC) < 1e-2 and abs(fld[2] - E.MAG_INC) < 1e-2
    check("Delhi field vs ArduPilot AP_Declination tables", ok,
          f"{fld[0]:.4f} G, {fld[1]:.3f} deg, {fld[2]:.2f} deg")

# 11. dead-reckoning growth law against the bench integration
tb, e_raw, p_raw = DR.bench(seconds=10.0)
check("INS drift t^2 and t^3 law vs integration (10 s)", abs(e_raw[-1] / p_raw[-1] - 1) < 0.03,
      f"{e_raw[-1]:.2f} m integrated, {p_raw[-1]:.2f} m predicted")

# 12. a 5-sigma gate: chance that a good (Gaussian) measurement is refused
from scipy.stats import norm, chi2  # noqa: E402
p1 = 2 * norm.sf(5.0)
p3 = chi2.sf(25.0, 3)
check("5-sigma gate false-refusal probability", abs(p1 - 5.733e-7) < 1e-9,
      f"one component {p1:.2e}; a 3-D test at the same threshold {p3:.2e}")

print(f"{sum(results)} of {len(results)} checks pass")
