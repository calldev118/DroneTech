"""Section 24.7 and Lab 24.3: flying RD-2 on three rotors after motor 1 (front-right, CCW)
fails, in the spirit of Mueller and D'Andrea (ICRA 2014) and Sun et al. (RA-L 2021).

With one rotor gone a quad cannot hold its heading: the two CW rotors (3 and 4) now beat
the one CCW rotor left (2), so the drone spins. The trick is to accept the spin and steer a
body-fixed 'primary axis' n instead: the drone turns steadily about n, and tilting n tilts
the average thrust, which moves the drone. Rotor 2 (opposite the failed one) is kept
running at a fraction rho of the others' thrust; the moment it makes is balanced by the
gyroscopic moment of the spin, which needs n tilted a little from the body z axis.

  equilibrium(rho)   the steady spin: body rates, rotor speeds, primary axis (Chapter 20's
                     full model: rotor drag, inflow, propeller momentum)
  FTC                detection (rpm far below what the duty should give, from ESC telemetry)
                     then a reduced-attitude NDI controller on the three good rotors
"""
import math

import numpy as np
from scipy.optimize import fsolve

from quadsim import model as MD
from . import plant as PL

RD = MD.RD
FAILED = 0                       # motor 1, front-right, CCW
GOOD = [1, 2, 3]                 # motors 2 (rear-left, CCW), 3 (front-left, CW), 4 (rear-right, CW)


def moments_steady(P, w, om, v=np.zeros(3)):
    """Body force and moment with rotors at steady speeds om (shaft torque = drag torque),
    body rates w, velocity v (body), and the propellers' angular momentum."""
    x = MD.state0([0, 0, -10.0], P.n, w_rotor=0.0)
    x[3:6] = v
    x[10:13] = w
    x[13:] = om
    f = MD.forces(P, x, np.zeros(P.n))
    M = f["M"].copy()
    M[2] += -(P.spin * f["q_shaft"]).sum() + (P.spin * P.k_q * om * om).sum()
    return f["F"], M, f["h_rot"], f["thrust"]


def equilibrium(rho, P=None, guess=None):
    """Steady spinning hover on rotors 2-4 with thrust(2) = rho * thrust(3) = rho * thrust(4).
    Unknowns: body rates w (3) and rotor 3's speed; equations: no angular acceleration (3)
    and the thrust along the primary axis n = -w/|w| ... up ... equal to the weight."""
    P = P or MD.Params()
    J = P.inertia

    def rotors(o3):
        om = np.zeros(4)
        om[2] = om[3] = o3
        om[1] = math.sqrt(rho) * o3
        return om

    def eqs(z):
        w, o3 = z[:3], z[3]
        om = rotors(o3)
        F, M, h, _ = moments_steady(P, w, om)
        wdot = np.linalg.solve(J, M - np.cross(w, J @ w + h))
        n = w / np.linalg.norm(w)
        if n[2] > 0:                     # the primary axis points up: body -z side
            n = -n
        up = -F @ n                      # force along n (F is mostly along -z, n too)
        return list(wdot) + [(-up - P.mass * RD.G) / 10.0]

    z0 = guess if guess is not None else np.array([0.5, 0.5, -25.0, RD.W_HOVER * 1.3])
    z, info, ok, msg = fsolve(eqs, z0, full_output=True)
    w, o3 = z[:3], z[3]
    om = rotors(o3)
    n = w / np.linalg.norm(w)
    if n[2] > 0:
        n = -n
    _, _, _, thrust = moments_steady(P, w, om)
    return dict(ok=bool(ok == 1), w=w, om=om, n=n, thrust=thrust,
                tilt_deg=math.degrees(math.acos(min(1.0, -n[2]))),
                spin=float(np.linalg.norm(w)), resid=float(np.abs(info["fvec"]).max()))


class FTC:
    """Wraps the normal flight controller; on detecting a dead motor it switches to the
    primary-axis controller and holds position, then lands when asked (sp['land'])."""
    dt = 0.00125                       # called every simulator step; runs at 400 Hz

    def __init__(self, normal, rho=0.5, pos_wn=0.9, pos_zeta=0.9, axis_p=6.0, rate_k=12.0,
                 detect=True, detect_ms=40.0, P=None, enable=True, use_rotor2=True):
        self.normal, self.enable, self.detect = normal, enable, detect
        self.P = P or MD.Params()
        self.eq = equilibrium(rho if use_rotor2 else 0.0, self.P)
        self.n_bar = self.eq["n"]
        self.use_rotor2 = use_rotor2
        self.kp, self.kd = pos_wn ** 2, 2 * pos_zeta * pos_wn
        self.axis_p, self.rate_k = axis_p, rate_k
        self.detect_s = detect_ms / 1000.0
        self.failed_at, self.low_t = None, 0.0
        self.om_exp = None
        self.k_loop = int(round(0.0025 / self.dt))
        self.k = 0
        self.u = np.full(4, RD.U_HOVER)
        self.hold = None
        self.integ = np.zeros(3)
        self.log = {}
        self.rows = []
        # rotors 2-4: [T, Mx, My] = B3 f
        self.B3 = PL.B[:3][:, GOOD]
        self.B3_inv = np.linalg.inv(self.B3)

    def _detector(self, u, om):
        """Expected rotor speed from the duty (first-order, the motor time constant); a motor
        far below it for detect_ms is declared failed (ESC rpm telemetry, Chapter 18)."""
        dt = self.dt
        w_ss = np.array([RD.motor_steady(ui) for ui in np.clip(u, 0, 1)]) if self.k % 8 == 0 \
            else getattr(self, "_w_ss", np.full(4, RD.W_HOVER))
        self._w_ss = w_ss
        if self.om_exp is None:
            self.om_exp = om.copy()
        self.om_exp += (w_ss - self.om_exp) * dt / RD.TAU_MOTOR
        low = om < 0.5 * self.om_exp
        self.low_t = self.low_t + dt if low[FAILED] else 0.0
        return self.low_t >= self.detect_s

    def __call__(self, t, x, sp):
        om = x[13:]
        if self.failed_at is None and sp.get("told_failed"):     # perfect, instant detection
            self.failed_at = t
            self.hold = x[0:3].copy()
        if self.failed_at is None:
            self.u = self.normal(t, x, sp)
            if self.enable and self.detect and self._detector(self.u, om):
                self.failed_at = t
                self.hold = x[0:3].copy()
            self.k += 1
            return self.u
        if self.k % self.k_loop == 0:
            self.u = self._ftc(t, x, sp)
        self.k += 1
        return self.u

    def _ftc(self, t, x, sp):
        P = self.P
        pos, vel, q, w = x[0:3], x[3:6], x[6:10], x[10:13]
        om = np.maximum(x[13:], 0.0)
        R = PL.dcm(q)
        # ---- position: hold the point where the failure was found, or come down
        target = self.hold.copy()
        v_t = np.zeros(3)
        if sp.get("land_at") is not None and t >= sp["land_at"]:
            v_t[2] = sp.get("land_speed", 1.0)
            target[2] = min(self.hold[2] + v_t[2] * (t - sp["land_at"]), 0.0)
        e_p, e_v = pos - target, vel - v_t
        self.integ = np.clip(self.integ + e_p * 0.0025, -2, 2)
        a_des = -self.kp * e_p - self.kd * e_v - 0.1 * self.integ
        a_h = a_des[:2]
        if np.linalg.norm(a_h) > 3.0:
            a_des[:2] = a_h / np.linalg.norm(a_h) * 3.0
        f_w = P.mass * (a_des - RD.G * np.array([0, 0, 1.0]))     # force wanted, NED
        n_d_world = -f_w / np.linalg.norm(f_w)                      # 'up' direction wanted
        n_d = R.T @ n_d_world                                       # ... in body axes
        n_bar = self.n_bar
        # ---- reduced attitude: turn n_bar onto n_d; spin about n_bar left free
        w_par = (w @ n_bar) * n_bar
        w_des = w_par + self.axis_p * np.cross(n_bar, n_d)
        alpha = self.rate_k * (w_des - w)
        J = P.inertia
        h = np.array([0.0, 0.0, -RD.J_ROTOR * (P.spin * om).sum()])
        M = J @ alpha + np.cross(w, J @ w + h)
        # thrust: the force along n_bar must carry the wanted force
        cos_n = max(-n_bar[2], 0.5)                       # thrust axis is -z; n_bar near it
        T = min(np.linalg.norm(f_w) / cos_n, 3 * PL.F_MAX)
        f3 = self.allocate3(T, M[0], M[1])
        f = np.zeros(4)
        f[GOOD] = f3
        u = PL.duty_for_thrust(f)
        u[FAILED] = 0.0
        if self.k % 8 == 0:
            self.rows.append(np.concatenate([[t], n_d, w, f, [T]]))
        return u

    def allocate3(self, T, mx, my):
        """Rotor 2-4 thrusts for [T, Mx, My], each within [0, F_MAX]; when that is impossible
        the moments win over the thrust (weighted least squares with bounds)."""
        f = self.B3_inv @ np.array([T, mx, my])
        if f.min() >= 0.0 and f.max() <= PL.F_MAX:
            return f
        from scipy.optimize import lsq_linear
        W = np.diag([1.0, 8.0, 8.0])
        r = lsq_linear(W @ self.B3, W @ np.array([T, mx, my]), bounds=(0.0, PL.F_MAX))
        return r.x

    def ctl_log(self):
        a = np.array(self.rows) if self.rows else np.zeros((0, 12))
        return dict(t=a[:, 0], n_d=a[:, 1:4], w=a[:, 4:7], f=a[:, 7:11], T=a[:, 11])


class MotorMonitor:
    """Failure detector from ESC rpm telemetry: each rotor's speed is compared with the
    speed its duty should give (first-order with the motor time constant); a rotor below
    half of that for detect_ms is declared failed."""

    def __init__(self, n, detect_ms=40.0, dt=0.0025):
        self.n, self.dt, self.need = n, dt, detect_ms / 1000.0
        self.exp, self.low = None, np.zeros(n)
        self.k = 0
        self.w_ss = np.full(n, RD.W_HOVER)

    def __call__(self, u, om):
        if self.k % 4 == 0:
            self.w_ss = np.array([RD.motor_steady(ui, self.n) for ui in np.clip(u, 0, 1)])
        self.k += 1
        if self.exp is None:
            self.exp = np.array(om, float)
        self.exp += (self.w_ss - self.exp) * self.dt / RD.TAU_MOTOR
        bad = om < 0.5 * self.exp
        self.low = np.where(bad, self.low + self.dt, 0.0)
        return np.where(self.low >= self.need)[0]


class AwareFC:
    """A DirectFC whose mixer drops a motor once the monitor declares it failed (what PX4
    does with CA_FAILURE_MODE = 1 after its failure detector fires)."""

    def __init__(self, ctrl, detect_ms=40.0, aware=True):
        self.ctrl, self.aware = ctrl, aware
        self.dt, self.log = ctrl.dt, ctrl.log
        self.mon = MotorMonitor(ctrl.mix.n, detect_ms, ctrl.dt)
        self.u = None
        self.detected = None

    def __call__(self, t, x, sp):
        u = self.ctrl(t, x, sp)
        if self.aware and self.detected is None:
            bad = self.mon(u, x[13:])
            if len(bad):
                self.detected = (t, int(bad[0]))
                self.ctrl.mix.ok[bad[0]] = 0.0
        return u


def acai(B, f_max, G):
    """Available control authority index (Du, Quan and Cai): the distance from the hover
    demand G = [m g, 0, 0, 0] to the edge of everything the rotors can make,
    {B f : 0 <= f <= f_max}. Positive: every small correction in every direction is still
    possible. Zero: some direction is lost. Negative: the drone cannot even hover.
    The set is a zonotope; its faces are normal to vectors orthogonal to 3 of B's columns."""
    from itertools import combinations
    n, m = B.shape
    c = 0.5 * f_max * B.sum(axis=1)
    best = np.inf
    for S in combinations(range(m), n - 1):
        A = B[:, S]
        u, s, vt = np.linalg.svd(A.T)
        if s[-1] < 1e-9 * s[0]:
            continue
        xi = vt[-1]                                   # unit normal to the three columns
        h = 0.5 * f_max * np.abs(xi @ B).sum()
        best = min(best, h - abs(xi @ (G - c)))
    return float(best)
