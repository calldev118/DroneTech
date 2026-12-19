"""Section 24.1-24.2 and Lab 24.1: three position controllers on top of the same ArduPilot
attitude and rate loops (Chapter 23's rd2fc). This is how research LQR and MPC controllers
usually fly on PX4 or ArduPilot: they send an acceleration (lean and thrust) target to the
autopilot's attitude controller.

  'pid'  ArduPilot's own AC_PosControl, fed the trajectory's position, velocity and
         acceleration (Guided mode's set_pos_vel_accel)
  LQR    per-axis LQR with integral action on a model of the closed attitude loop
  MPC    one QP over all three axes every 20 ms: 1 s of preview, the 30 deg lean limit as
         an octagon, a disturbance estimate for zero steady error
"""
import math

import casadi as ca
import numpy as np
import scipy.linalg as sla
from rd2fc import fc as FC
from rd2fc.position import PosControl
from rd2fc.shaping import sqrt_controller

G = 9.80665


# --------------------------------------------------------------------------- the plumbing
class TrackPos(PosControl):
    """ArduPilot's position controller, with the targets set from a trajectory and,
    optionally, the acceleration chosen by an outer controller instead."""

    def _noisy(self, pos, vel):
        return pos + self.fc.n_p, vel + self.fc.n_v

    def input_pos(self, dest):
        p, v, a = self.fc.target[:3]
        self.p_d, self.v_d, self.a_d = np.array(p, float), np.array(v, float), np.array(a, float)

    def update_ne(self, pos, vel):
        v_true = vel
        pos, vel = self._noisy(pos, vel)
        if self.fc.outer is None:
            return self._ap_update_ne(pos, vel)
        self.fc.outer.v_true = v_true          # acceleration comes from the accelerometer
        a = self.fc.outer.accel(self.fc.t_now, pos, vel, self.fc.target)
        self.a_cmd = a
        self.v_target[:] = self.fc.target[1]
        self.a_target[:] = a
        return np.array([a[0], a[1], -G])

    def _ap_update_ne(self, pos, vel):
        """AC_PosControl::NE_update_controller with its limit vector: while the lean limit
        clips the acceleration, the velocity integrator may not grow in that direction
        (AC_PID_2D::update_i). Chapter 23's port left this out; it matters only when the
        trajectory asks for more lean than allowed."""
        dt = self.dt
        err = self.p_d[:2] - pos[:2]
        n = np.linalg.norm(err)
        corr = np.zeros(2)
        if n > 1e-9:
            corr = err / n * sqrt_controller(n, self.kp_ne, self.a_ne_max, dt)
        v_t = corr + self.v_d[:2]
        i0 = np.array([self.vel_ne.x.integ, self.vel_ne.y.integ])
        a_pid = self.vel_ne.update(v_t, vel[:2], dt)
        i1 = np.array([self.vel_ne.x.integ, self.vel_ne.y.integ])
        lim = getattr(self, "limit_vec", np.zeros(2))
        if (i1 - i0) @ lim > 0 and np.linalg.norm(i1) > np.linalg.norm(i0):
            i1 = i1 * np.linalg.norm(i0) / np.linalg.norm(i1)
            a_pid = a_pid - (np.array([self.vel_ne.x.integ, self.vel_ne.y.integ]) - i1)
            self.vel_ne.x.integ, self.vel_ne.y.integ = i1
        a_t = a_pid + self.a_d[:2]
        a_lim = G * math.tan(self.angle_max)
        na = np.linalg.norm(a_t)
        self.limit_vec = a_t.copy() if na > a_lim else np.zeros(2)
        if na > a_lim:
            a_t = a_t * a_lim / na
        self.v_target[:2], self.a_target[:2] = v_t, a_t
        return np.array([a_t[0], a_t[1], -G])

    def update_d(self, pos, vel, acc_d_meas, limit_low=False, limit_high=False):
        pos, vel = self._noisy(pos, vel)
        if self.fc.outer is None:
            return super().update_d(pos, vel, acc_d_meas, limit_low, limit_high)
        return self.hover * (G - self.a_cmd[2]) / G      # thrust share for the vertical accel


class AdvFC(FC.FlightController):
    """Chapter 23's flight controller whose position loops can be replaced by `outer`.
    est_noise = (sigma_p m, tau_p s, sigma_v m/s, tau_v s): the position and velocity the
    loops see carry coloured noise (first-order Gauss-Markov), the size of Chapter 22's
    estimator errors (ASSUMED values)."""

    def __init__(self, outer=None, est_noise=None, noise_seed=7, **kw):
        super().__init__(**kw)
        self.outer = outer
        self.est_noise = est_noise
        self.n_rng = np.random.default_rng(noise_seed)
        self.n_p, self.n_v = np.zeros(3), np.zeros(3)
        self.pos.__class__ = TrackPos
        self.pos.fc = self
        self.target = (np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3))
        self.t_now = 0.0

    def __call__(self, t, x, sp):
        self.t_now = t
        if self.est_noise is not None:
            sp_, tp, sv, tv = self.est_noise
            dt = self.dt
            for n, sg, tau in ((self.n_p, sp_, tp), (self.n_v, sv, tv)):
                n += -n * dt / tau + sg * math.sqrt(2 * dt / tau) * self.n_rng.standard_normal(3)
        if "target" in sp:
            self.target = sp["target"]
        return super().__call__(t, x, sp)


def track_setpoint(traj, yaw=0.0):
    return lambda t: {"mode": "pos", "pos": traj(t)[0], "yaw": yaw, "target": traj(t)}


# ----------------------------------------------------------------- the design model
def axis_model(tau1, tau2, b=0.0):
    """One axis with the closed attitude (or thrust) loop as two first-order lags:
    states (position, velocity, acceleration a1, inner lag state a2), input = commanded
    acceleration u:  v' = a1 - b v,  a1' = (a2 - a1) / tau1,  a2' = (u - a2) / tau2.
    b is the velocity damping the air gives (heave damping in the vertical)."""
    A = np.array([[0, 1, 0, 0], [0, -b, 1, 0], [0, 0, -1 / tau1, 1 / tau1],
                  [0, 0, 0, -1 / tau2]], float)
    B = np.array([[0], [0], [0], [1 / tau2]], float)
    return A, B


def feedforward(ref, tau1, tau2, b):
    """Reference states and input that make the model follow (p, v, a, jerk, snap) exactly
    (the model is linear and flat): a1 = a + b v, a2 = a1 + tau1 a1', u = a2 + tau2 a2'."""
    p, v, a, j, s = ref
    a1 = a + b * v
    a1d = j + b * a
    a1dd = s + b * j
    a2 = a1 + tau1 * a1d
    u = a2 + tau2 * (a1d + tau1 * a1dd)
    return a1, a2, u


def c2d(A, B, dt):
    n, m = B.shape
    M = sla.expm(np.block([[A, B], [np.zeros((m, n + m))]]) * dt)
    return M[:n, :n], M[:n, n:]


# ------------------------------------------------------------------------------ LQR
class _AxisModels:
    """Common parts: the identified models (one for north and east, one for down), the
    measured acceleration and the model's own lag states driven by the commands."""

    def _setup(self, model_h, model_v, dt):
        self.models = [model_h, model_h, model_v]
        self.dt = dt
        self.v_prev, self.a_f = None, np.zeros(3)
        self.lag = np.zeros((3, 2))            # model states a1, a2 per axis
        self.u_last = np.zeros(3)

    def _measure(self, vel):
        """Acceleration as the accelerometer gives it (here: the true velocity's change,
        through the 20 Hz accelerometer filter), not the noisy estimate differentiated."""
        v_acc = getattr(self, "v_true", vel)
        if self.v_prev is None:
            self.v_prev = v_acc.copy()
        a_meas = (v_acc - self.v_prev) / self.dt
        self.v_prev = v_acc.copy()
        self.a_f += (a_meas - self.a_f) * self.dt / (self.dt + 1 / (2 * math.pi * 20.0))
        for ax, (t1, t2, b) in enumerate(self.models):       # advance the model lags
            a1, a2 = self.lag[ax]
            a2 += (self.u_last[ax] - a2) * self.dt / t2
            a1 += (a2 - a1) * self.dt / t1
            self.lag[ax] = a1, a2


class LQROuter(_AxisModels):
    """Per-axis LQR with integral action on the identified model. State: integral of the
    position error, then the errors of position, velocity, a1 and a2 against the reference
    states of the flat model (feed-forward). a1 is the measured acceleration; a2, inside the
    attitude loop, is the model's own estimate."""

    def __init__(self, model_h, model_v, q=(4.0, 16.0, 4.0, 0.2, 0.05),
                 q_v=(200.0, 400.0, 20.0, 4.0, 0.2), r=1.0, dt=0.0025,
                 a_max=G * math.tan(math.radians(30.0)), i_max=2.0):
        self._setup(model_h, model_v, dt)
        self.a_max, self.i_max, self.q, self.q_v, self.r = a_max, i_max, q, q_v, r
        self.K = np.array([self.gain(*m, q=qq, r=r) for m, qq in zip(self.models, (q, q, q_v))])
        self.integ = np.zeros(3)

    @staticmethod
    def gain(t1, t2, b, q, r):
        A, B = axis_model(t1, t2, b)
        Ai = np.zeros((5, 5))
        Ai[0, 1] = 1.0
        Ai[1:, 1:] = A
        Bi = np.vstack([[0.0], B])
        P = sla.solve_continuous_are(Ai, Bi, np.diag(q), np.array([[r]]))
        return (Bi.T @ P / r).ravel()

    def accel(self, t, pos, vel, target):
        self._measure(vel)
        u = np.zeros(3)
        for ax, (t1, t2, b) in enumerate(self.models):
            ref = [np.asarray(c)[ax] for c in target]
            a1r, a2r, uff = feedforward(ref, t1, t2, b)
            e_p, e_v = pos[ax] - ref[0], vel[ax] - ref[1]
            self.integ[ax] = min(max(self.integ[ax] + e_p * self.dt, -self.i_max), self.i_max)
            a1 = self.a_f[ax] + b * self.v_true[ax]    # thrust-made acceleration (model a1)
            x = np.array([self.integ[ax], e_p, e_v, a1 - a1r, self.lag[ax, 1] - a2r])
            u[ax] = uff - self.K[ax] @ x
        u = limit_accel(u, self.a_max)
        self.u_last = u
        return u


def limit_accel(a, a_max, a_up=4.0, a_dn=4.0):
    a = np.array(a, float)
    n = math.hypot(a[0], a[1])
    if n > a_max:
        a[:2] *= a_max / n
    a[2] = min(max(a[2], -a_up), a_dn)
    return a


# ------------------------------------------------------------------------------ MPC
class MPCOuter(_AxisModels):
    """Linear MPC: horizon N steps of dt_mpc on the identified model of each axis, input =
    commanded acceleration. Cost: position and velocity errors (qp, qv), the input's
    distance from the flat model's feed-forward (r) and input changes (s). Constraints:
    horizontal command inside an octagon of radius a_max (the 30 deg lean limit), vertical
    within [-a_up, a_dn]. The unmodelled acceleration (wind, model error) is estimated as
    measured minus model acceleration and added to the prediction: zero steady error."""

    def __init__(self, model_h, model_v, N=20, dt_mpc=0.05, dt=0.0025, qp=40.0, qv=4.0,
                 qp_v=200.0, qv_v=10.0, r=1.0, s=4.0, a_max=G * math.tan(math.radians(30.0)),
                 a_up=4.0, a_dn=4.0, dist_tc=(0.3, 0.3, 0.1), solver="qpoases", traj=None):
        self._setup(model_h, model_v, dt)
        self.N, self.dtm, self.traj = N, dt_mpc, traj
        self.every = max(1, int(round(dt_mpc / dt)))
        self.a_max, self.a_up, self.a_dn = a_max, a_up, a_dn
        self.dist_tc = np.array(dist_tc, float)
        self.k = 0
        self.a_hold = np.zeros(3)
        self.d_hat = np.zeros(3)
        self.last_plan = None
        self.Phi, self.Gam, self.Dd = [], [], []
        for (t1, t2, b) in self.models:
            A, B = axis_model(t1, t2, b)
            Ad, Bd = c2d(A, B, dt_mpc)
            E = np.array([[0.0], [1.0], [0.0], [0.0]])      # disturbance enters like a1
            Ed = c2d(A, E, dt_mpc)[1]
            nx = A.shape[0]
            Phi, Gam, Dd = np.zeros((2 * N, nx)), np.zeros((2 * N, N)), np.zeros(2 * N)
            pw = [np.eye(nx)]
            for _ in range(N):
                pw.append(Ad @ pw[-1])
            for k in range(N):
                Phi[2 * k:2 * k + 2] = pw[k + 1][:2]
                for j in range(k + 1):
                    Gam[2 * k:2 * k + 2, j] = (pw[k - j] @ Bd)[:2, 0]
                Dd[2 * k:2 * k + 2] = sum(pw[i] @ Ed for i in range(k + 1))[:2, 0]
            self.Phi.append(Phi)
            self.Gam.append(Gam)
            self.Dd.append(Dd)
        self.Qs = [np.kron(np.eye(N), np.diag(w)) for w in ((qp, qv), (qp, qv), (qp_v, qv_v))]
        self.Dm = np.eye(N) - np.eye(N, k=-1)
        self.r, self.s = r, s
        H = sla.block_diag(*[Gm.T @ Q @ Gm + r * np.eye(N) + s * self.Dm.T @ self.Dm
                             for Gm, Q in zip(self.Gam, self.Qs)])
        self.H = 0.5 * (H + H.T)
        th = np.arange(8) * math.pi / 4
        self.A = np.zeros((8 * N, 3 * N))
        for k in range(N):
            for i, a in enumerate(th):
                self.A[8 * k + i, k] = math.cos(a)
                self.A[8 * k + i, N + k] = math.sin(a)
        self.uba = np.full(8 * N, a_max * math.cos(math.pi / 8))   # octagon inside the circle
        self.lba = np.full(8 * N, -1e9)
        self.lbx = np.concatenate([np.full(2 * N, -1e3), np.full(N, -a_up)])
        self.ubx = np.concatenate([np.full(2 * N, 1e3), np.full(N, a_dn)])
        opts = {"printLevel": "none"} if solver == "qpoases" else {"verbose": False}
        self.solver = ca.conic("mpc", solver, {"h": ca.DM(self.H).sparsity(),
                                               "a": ca.DM(self.A).sparsity()}, opts)
        self.Hdm, self.Adm = ca.DM(self.H), ca.DM(self.A)
        self.n_solves, self.solve_time, self.n_active = 0, 0.0, 0

    def plan(self, t, pos, vel):
        import time
        N, dtm = self.N, self.dtm
        refs = [self.traj(t + (k + 1) * dtm) for k in range(N)]
        g = []
        for ax, (t1, t2, b) in enumerate(self.models):
            x0 = np.array([pos[ax], vel[ax], self.lag[ax, 0], self.lag[ax, 1]])
            r = np.concatenate([[rf[0][ax], rf[1][ax]] for rf in refs])
            uff = np.array([feedforward([np.asarray(c)[ax] for c in rf], t1, t2, b)[2]
                            for rf in refs])
            free = self.Phi[ax] @ x0 + self.Dd[ax] * self.d_hat[ax] - r
            d0 = np.zeros(N)
            d0[0] = self.u_last[ax]
            g.append(self.Gam[ax].T @ self.Qs[ax] @ free - self.r * uff - self.s * self.Dm.T @ d0)
        t0 = time.perf_counter()
        sol = self.solver(h=self.Hdm, g=ca.DM(np.concatenate(g)), a=self.Adm, lba=self.lba,
                          uba=self.uba, lbx=self.lbx, ubx=self.ubx)
        self.solve_time += time.perf_counter() - t0
        self.n_solves += 1
        U = np.array(sol["x"]).ravel().reshape(3, N)
        if np.any(self.A @ U.ravel() > self.uba - 1e-6):
            self.n_active += 1
        self.last_plan = (t, U, refs, self.d_hat.copy())
        return U[:, 0]

    def accel(self, t, pos, vel, target):
        self._measure(vel)
        b = np.array([m[2] for m in self.models])
        a1 = self.a_f + b * self.v_true               # measured thrust-made acceleration
        self.d_hat += (a1 - self.lag[:, 0] - self.d_hat) * self.dt / self.dist_tc
        if self.k % self.every == 0:
            self.a_hold = self.plan(t, pos, vel)
        self.k += 1
        self.u_last = self.a_hold
        return self.a_hold


# ------------------------------------------------------------------ identification
class StepOuter:
    """Commands a step of acceleration on one axis (for identifying the inner loops)."""

    def __init__(self, ax, amp, t0=1.0):
        self.ax, self.amp, self.t0 = ax, amp, t0

    def accel(self, t, pos, vel, target):
        a = np.zeros(3)
        if t >= self.t0:
            a[self.ax] = self.amp
        return a


def fit_axis(t, v, amp, t0=1.0, t_fit=2.0):
    """Fit (tau1, tau2, b) of axis_model to a velocity step response by least squares."""
    from scipy.optimize import least_squares
    from scipy.signal import lsim
    m = (t >= t0) & (t <= t0 + t_fit)
    tt, y = t[m] - t0, (v[m] - v[m][0]) / amp

    def resid(z):
        t1, t2, b = z
        den = np.polymul(np.polymul([t1, 1], [t2, 1]), [1, b])
        return lsim(([1.0], den), np.ones_like(tt), tt)[1] - y
    r = least_squares(resid, [0.15, 0.08, 0.1], bounds=([0.01, 0.005, 0.0], [1.0, 0.5, 3.0]))
    return [float(z) for z in r.x], float(np.sqrt(np.mean(r.fun ** 2)))
