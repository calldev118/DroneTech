"""Section 23.10: check the rd2fc flight controller's building blocks.

Each check compares a piece of labs/ch23/rd2fc with an independent answer: a closed-form
formula, SciPy, python-control or a direct numerical test. Prints PASS/FAIL for each.
Run: python labs/ch23/check_tools.py      (a few seconds)
"""
import math
import sys
from pathlib import Path

import control as ct
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fcl  # noqa: E402,F401  (sets up the paths to Chapters 4, 20 and 21)
from rd2fc.pid import PID  # noqa: E402
from rd2fc.shaping import sqrt_controller, shape_vel_accel  # noqa: E402
from rd2fc.motors import Motors  # noqa: E402
from rd2fc.attitude import rot_vec, thrust_vector_rotation_angles  # noqa: E402
from rotlib import q_mul, q_conj, euler_to_q  # noqa: E402
from filters.biquad import LowPass2p  # noqa: E402

results = []


def check(name, ours, theirs, tol):
    ok = abs(ours - theirs) <= tol * max(1.0, abs(theirs))
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name:46s} ours {ours:12.6g}  check {theirs:12.6g}")


# 1-2. sqrt controller: joins P smoothly, and far out it is the braking law w^2 / 2a
K, A = 4.5, math.radians(550)
corner = A / K ** 2
check("sqrt: value at the corner = K e", sqrt_controller(corner * 1.000001, K, A), K * corner, 1e-5)
e = math.radians(60)
w = sqrt_controller(e, K, A)
check("sqrt: braking angle + corner/2 = error", w * w / (2 * A) + corner / 2, e, 1e-9)

# 3. derivative kick: first D value after a step = Kd * (step/dt) * alpha(20 Hz)
dt, kd, step = 0.0025, 0.0036, math.radians(90)
pid = PID(0.0, 0.0, kd, 0.5, fltt=0.0, flte=0.0, fltd=20.0)
pid.update(0.0, 0.0, dt)
pid.update(step, 0.0, dt)
tau = 1 / (2 * math.pi * 20)
check("PID: derivative kick, first sample", pid.d, kd * step / dt * dt / (dt + tau), 1e-9)

# 4. integrator: frozen while saturated, free otherwise
pid = PID(0.0, 1.0, 0.0, 0.5)
for _ in range(100):
    pid.update(1.0, 0.0, 0.01, limit=True)
check("PID: integrator frozen while limited", pid.integ, 0.0, 1e-12)
for _ in range(100):
    pid.update(1.0, 0.0, 0.01, limit=False)
check("PID: integrator clamped at IMAX (1 s, e 1)", pid.integ, 0.5, 1e-9)

# 5. thrust linearisation: the model curve applied to the ESC command returns the demand
m = Motors(fcl.MD.Params().r, fcl.MD.Params().spin, expo=0.07)
worst = 0.0
for v in (16.8, 14.98, 13.2):
    m.set_voltage(v)
    for d in np.linspace(0.05, 0.6, 12):
        a = (m.actuator(np.array([d * m.gain]))[0] - 0.15) / 0.80     # ratio above spin_min
        x = a * m.v_frac                                                # effective voltage
        worst = max(worst, abs(((1 - m.expo) * x + m.expo * x * x) - d))
check("motors: curve(actuator(demand)) = demand", worst, 0.0, 1e-9)

# 6. mixer: inside its limits it delivers exactly the roll, pitch and yaw asked
m.set_voltage(16.8)
m.mix(0.1, -0.05, 0.03, 0.44, 0.44)
sh = m.thrust_out
check("mixer: roll delivered", float(sh @ m.f_r) / float(m.f_r @ m.f_r), 0.1, 1e-9)
check("mixer: yaw delivered", float(sh @ m.f_y) / float(m.f_y @ m.f_y), 0.03, 1e-9)

# 7. quaternion attitude error = SciPy's relative rotation vector (body axes)
qb = euler_to_q(0.4, -0.2, 1.0)
qt = euler_to_q(-0.3, 0.5, -0.7)
ours = rot_vec(q_mul(q_conj(qb), qt))
rb = Rotation.from_quat([qb[1], qb[2], qb[3], qb[0]])
rt = Rotation.from_quat([qt[1], qt[2], qt[3], qt[0]])
theirs = (rb.inv() * rt).as_rotvec()
check("attitude error vs SciPy (rad, worst axis)", float(np.abs(ours - theirs).max()), 0.0, 1e-9)

# 8. thrust/heading split: a pure tilt has no heading error, and its angle is the tilt
_, _, lean, err = thrust_vector_rotation_angles(euler_to_q(0.0, 0.0, 0.0), euler_to_q(0.5, 0.3, 0.0))
z = Rotation.from_euler("ZYX", [0.0, 0.3, 0.5]).apply([0, 0, 1.0])
check("split: thrust error angle = tilt angle", err, math.acos(z[2]), 1e-9)

# 9. gyro low-pass phase at RD-2's crossover vs SciPy
fs = 2000.0
lp = LowPass2p(fs, 40.0)
b, a = lp.coeffs()
_, h = signal.freqz(b, a, worN=[15.5 / (2 * math.pi)], fs=fs)
x = 15.5 / (2 * math.pi) / 40.0
check("40 Hz biquad phase at 15.5 rad/s (deg)", math.degrees(np.angle(h[0])),
      -math.degrees(math.atan2(math.sqrt(2) * x, 1 - x * x)), 2e-2)

# 10. command model: acceleration and jerk stay inside their limits
v = acc = 0.0
amax, jmax, dt = 2.5, 5.0, 0.0025
acc_hist = []
for _ in range(2000):
    acc = shape_vel_accel(2.5, 0.0, v, acc, -amax, amax, jmax, dt)
    v += acc * dt
    acc_hist.append(acc)
jerk = np.abs(np.diff(acc_hist)).max() / dt
check("shape_vel_accel: peak |accel| <= limit", max(np.abs(acc_hist).max(), amax), amax, 1e-9)
check("shape_vel_accel: peak jerk <= limit", max(jerk, jmax), jmax, 1e-6)

# 11. rate-loop margins: our model vs python-control (RD-2's set)
sys.path.insert(0, str(HERE.parents[0] / "ch21"))
import ctl  # noqa: E402
g = dict(ctl.GAINS, kp=0.09 * 3.572, ki=0.09 * 3.572, kd=0.0036 * 3.572, gyro_hz=40.0)
L, *_ = ctl.rate_loop(g)
mm = ctl.margins(L, ctl.loop_delay())
num, den = ct.pade(ctl.loop_delay(), 6)
gm, pm, wg, wc = ct.margin(ct.tf(*L) * ct.tf(num, den))
check("RD-2 set: phase margin vs python-control", mm["pm"], pm, 1e-3)

print(f"\n{sum(results)} of {len(results)} checks pass")
sys.exit(0 if all(results) else 1)
