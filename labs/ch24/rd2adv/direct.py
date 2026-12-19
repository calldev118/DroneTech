"""Sections 24.3-24.6 and Lab 24.2: a complete controller from a position target to motor
duties, with interchangeable parts.

  outer     position PID with the trajectory's acceleration as feed-forward; optional
            disturbance observer (dob=True) or adaptive mass (adapt=True)
  attitude  geometric (Lee, Leok and McClamroch 2010): desired rotation R_d from the thrust
            direction and yaw, attitude error e_R on SO(3), rate target with the flatness
            feed-forward Omega_d, Omega_d' of the trajectory (ff=True)
  inner     what turns the angular-acceleration demand into body moments:
            'pid'   ArduPilot-style rate PID (Chapter 23's RD-2 gains, in N m)
            'ndi'   nonlinear dynamic inversion  M = J a_d + w x (J w + h_rotors)
            'indi'  incremental NDI  M = M_measured + J (a_d - w'_measured), with the
                    moment measured from ESC rpm telemetry, both through the same filter
            'smc'   NDI plus a sliding-mode term  K tanh(s / phi)   (phi -> 0: sign(s))
  mixer     rotor thrusts from total thrust and moments (yaw given up first), then duty from
            the steady thrust map (Chapter 23's thrust linearisation)

The controller reads the true state with gyro noise added (Chapter 22 supplies the rest);
it runs at 400 Hz.
"""
import math

import numpy as np

from . import plant as PL

E3 = np.array([0.0, 0.0, 1.0])


def hat(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def vee(M):
    return np.array([M[2, 1], M[0, 2], M[1, 0]])


def rot_from_thrust(t, yaw):
    """Desired rotation (body FRD -> NED) whose -z axis points along the force vector t."""
    b3 = -t / np.linalg.norm(t)
    b1c = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    b2 = np.cross(b3, b1c)
    b2 /= np.linalg.norm(b2)
    b1 = np.cross(b2, b3)
    return np.column_stack([b1, b2, b3])


class Biquad:
    """Second-order Butterworth low-pass (bilinear), vector input."""

    def __init__(self, fs, fc, n=3):
        k = math.tan(math.pi * fc / fs)
        q = 1 / math.sqrt(2)
        norm = 1 / (1 + k / q + k * k)
        self.b = np.array([k * k * norm, 2 * k * k * norm, k * k * norm])
        self.a = np.array([2 * (k * k - 1) * norm, (1 - k / q + k * k) * norm])
        self.x1 = self.x2 = self.y1 = self.y2 = None

    def __call__(self, x):
        x = np.asarray(x, float)
        if self.x1 is None:
            self.x1 = self.x2 = self.y1 = self.y2 = x.copy()
        y = self.b[0] * x + self.b[1] * self.x1 + self.b[2] * self.x2 \
            - self.a[0] * self.y1 - self.a[1] * self.y2
        self.x2, self.x1, self.y2, self.y1 = self.x1, x, self.y1, y
        return y


class DirectFC:
    dt = 0.0025

    def __init__(self, traj, inner="indi", ff=True, yaw=0.0, mass=PL.MASS, inertia=None,
                 pos_wn=1.6, pos_zeta=0.9, pos_ki=0.4, att_p=6.0, rate_k=15.0,
                 tilt_max=40.0, gyro_noise=True, seed=24, f_filt=30.0,
                 smc_k=0.8, smc_phi=0.3, dob=False, dob_tc=0.1, adapt=False,
                 adapt_gain=2.0, drag=None, i_max=3.0, mixer=None):
        self.traj, self.inner, self.ff, self.yaw = traj, inner, ff, yaw
        self.mix = mixer or PL.Mixer(PL.R_HUB, PL.SPIN)
        self.m_hat = mass                                    # the mass the controller believes
        self.J = PL.J.copy() if inertia is None else np.asarray(inertia, float)
        self.kp = pos_wn ** 2
        self.kd = 2 * pos_zeta * pos_wn
        self.ki, self.i_max = pos_ki, i_max
        self.att_p, self.rate_k = att_p, rate_k
        self.a_tilt = math.tan(math.radians(tilt_max))
        self.rng = np.random.default_rng(seed)
        self.gyro_sigma = 0.0028 * math.pi / 180 * math.sqrt(0.5 / self.dt) if gyro_noise else 0.0
        fs = 1 / self.dt
        self.f_w, self.f_m = Biquad(fs, f_filt), Biquad(fs, f_filt)      # INDI's twin filters
        self.f_d = Biquad(fs, 20.0)                                       # PID D-term filter
        self.smc_k, self.smc_phi = smc_k, smc_phi
        self.dob, self.dob_tc = dob, dob_tc
        self.adapt, self.adapt_gain = adapt, adapt_gain
        self.drag = drag                 # model of the air's force, used in the feed-forward
        # ArduPilot-style rate PID in N m: RD-2's gains times the roll/pitch unit (Ch 23)
        unit = 3.572
        self.pid_kp = np.array([0.09, 0.12, 0.18]) * unit
        self.pid_ki = np.array([0.09, 0.12, 0.018]) * unit
        self.pid_kd = np.array([0.0036, 0.0050, 0.0]) * unit
        self.pid_i = np.zeros(3)
        self.pid_d_prev = None
        self.integ = np.zeros(3)
        self.w_prev_f = None
        self.v_prev, self.a_f = None, np.zeros(3)
        self.acc_f = Biquad(fs, 10.0)
        self.d_hat = np.zeros(3)
        self.f_cmd = np.full(self.mix.n, mass * PL.G / self.mix.n)
        self.M_cmd = np.zeros(3)
        self.rows = []
        self.log = {}
        self.k = 0

    # --------------------------------------------------------------- reference attitude
    def ref_attitude(self, t, h=0.01):
        """R_d, Omega_d, Omega_d' of the reference alone (the flatness feed-forward):
        R_d(t) from the reference acceleration, rates by differencing R_d."""
        def Rd(tt):
            _, v, a = self.traj(tt)[:3]
            F = self.m_hat * (a - PL.G * E3)
            if self.drag is not None:
                F = F - self.drag.force(v)
            return rot_from_thrust(F, self.yaw)
        R0, Rp, Rm = Rd(t), Rd(t + h), Rd(t - h)
        W = vee(R0.T @ (Rp - Rm) / (2 * h))
        Wp = vee(Rp.T @ (Rd(t + 2 * h) - R0) / (2 * h))
        Wm = vee(Rm.T @ (R0 - Rd(t - 2 * h)) / (2 * h))
        return R0, W, (Wp - Wm) / (2 * h)

    # ------------------------------------------------------------------------- the loop
    def __call__(self, t, x, sp):
        pos, vel, q, w_true, om = x[0:3], x[3:6], x[6:10], x[10:13], x[13:]
        R = PL.dcm(q)
        w = w_true + self.gyro_sigma * self.rng.standard_normal(3)
        dt = self.dt
        p_r, v_r, a_r = self.traj(t)[:3]
        # measured acceleration (NED, from the velocity, i.e. the estimator's output)
        if self.v_prev is None:
            self.v_prev = vel.copy()
        a_meas = self.acc_f((vel - self.v_prev) / dt)
        self.v_prev = vel.copy()
        f_rot = PL.thrust_of_speed(np.maximum(om, 0.0))          # rotor thrusts from rpm
        # ---- outer: position -> desired force
        e_p, e_v = pos - p_r, vel - v_r
        i_lim = self.i_max / max(self.ki, 1e-6)                  # i_max is in m/s^2 of push
        self.integ = np.clip(self.integ + e_p * dt, -i_lim, i_lim)
        a_cmd = a_r - self.kp * e_p - self.kd * e_v - (0.0 if self.dob else self.ki) * self.integ
        thrust_now = R @ np.array([0.0, 0.0, -f_rot.sum()])     # force the rotors make (NED)
        if self.dob:     # what pushes the drone that the thrust does not explain (wind)
            d = self.m_hat * (a_meas - PL.G * E3) - thrust_now
            self.d_hat += (d - self.d_hat) * dt / self.dob_tc
            a_cmd = a_cmd - self.d_hat / self.m_hat
        if self.adapt:   # gradient law: believe a heavier drone while it sinks below target
            s = e_v[2] + 1.0 * e_p[2]
            self.m_hat = float(np.clip(self.m_hat + self.adapt_gain * s * dt, 0.8, 4.0))
        a_h = a_cmd[:2]
        lim = self.a_tilt * max(PL.G - a_cmd[2], 1.0)
        if np.linalg.norm(a_h) > lim:
            a_cmd[:2] = a_h / np.linalg.norm(a_h) * lim
        F = self.m_hat * (a_cmd - PL.G * E3)                    # force wanted (NED)
        if self.drag is not None:                               # ... plus what the air takes
            F = F - self.drag.force(vel)
        z_b = R[:, 2]
        T = max(-F @ z_b, 0.0)                                  # thrust: F along body -z
        # ---- attitude: geometric error on SO(3), rate target with flatness feed-forward
        Rd = rot_from_thrust(F, self.yaw)
        if self.ff:
            _, Wd, Wd_dot = self.ref_attitude(t)
            if self.ff == "rates":
                Wd_dot = np.zeros(3)
        else:
            Wd = Wd_dot = np.zeros(3)
        e_R = 0.5 * vee(Rd.T @ R - R.T @ Rd)
        w_ref = -self.att_p * e_R + R.T @ Rd @ Wd
        alpha_d = self.rate_k * (w_ref - w) + R.T @ Rd @ Wd_dot
        # ---- inner
        h_rot = np.array([0.0, 0.0, -PL.RD.J_ROTOR * (self.mix.spin * om).sum()])
        M = self.inner_moment(alpha_d, w_ref, w, h_rot, f_rot)
        self.M_cmd = M
        f = self.mix.allocate(T, M)
        self.f_cmd = f
        u = self.mix.duty(f)
        if self.k % 4 == 0:
            self.rows.append(np.concatenate([[t], e_R, w_ref, w, alpha_d, M, f[:4], [T, self.m_hat],
                                             self.d_hat, a_cmd]))
        self.k += 1
        self.log["cmd"] = u
        return u

    def inner_moment(self, alpha_d, w_ref, w, h_rot, f_rot):
        J = self.J
        if self.inner == "pid":
            e = w_ref - w
            d_meas = self.f_d(w)
            if self.pid_d_prev is None:
                self.pid_d_prev = d_meas.copy()
            d = -(d_meas - self.pid_d_prev) / self.dt               # D on the measurement
            self.pid_d_prev = d_meas
            self.pid_i = np.clip(self.pid_i + self.pid_ki * e * self.dt, -1.5, 1.5)
            return self.pid_kp * e + self.pid_i + self.pid_kd * d
        gyro = np.cross(w, J @ w + h_rot)
        if self.inner == "ndi":
            return J @ alpha_d + gyro
        if self.inner == "smc":
            s = w_ref - w
            if self.smc_phi > 0:
                sw = np.tanh(s / self.smc_phi)
            else:
                sw = np.sign(s)
            return J @ alpha_d + gyro + self.smc_k * sw * np.array([1.0, 1.0, 0.2])
        if self.inner == "indi":
            # angular acceleration from the filtered gyro, moment from the filtered rpm
            wf = self.f_w(w)
            if self.w_prev_f is None:
                self.w_prev_f = wf.copy()
            w_dot = (wf - self.w_prev_f) / self.dt
            self.w_prev_f = wf
            M_meas = self.f_m((self.mix.B @ f_rot)[1:])
            return M_meas + J @ (alpha_d - w_dot)
        raise ValueError(self.inner)

    def ctl_log(self):
        a = np.array(self.rows)
        cols = [("t", 1), ("e_R", 3), ("w_ref", 3), ("w", 3), ("alpha_d", 3), ("M", 3),
                ("f", 4), ("T", 1), ("m_hat", 1), ("d_hat", 3), ("a_cmd", 3)]
        out, j = {}, 0
        for n, k in cols:
            out[n] = a[:, j] if k == 1 else a[:, j:j + k]
            j += k
        return out


class DragModel:
    """The air's force on RD-2 (NED, N) at velocity v (still air): rotor drag, linear in the
    velocity across the rotors (mu per unit mass, Chapter 20), plus body drag, quadratic.
    Chapter 20's values: mu 0.07 1/s (ASSUMED), C_D A 0.0229 m^2 sideways, 0.06 m^2 vertical."""

    def __init__(self, mu=PL.RD.MU_ROTOR, cda_xy=PL.RD.CDA_XY, cda_z=PL.RD.CDA_Z,
                 mass=PL.MASS, rho=PL.RD.RHO):
        self.mu, self.cda, self.m, self.rho = mu, np.array([cda_xy, cda_xy, cda_z]), mass, rho

    def force(self, v):
        v = np.asarray(v, float)
        lin = -self.mu * self.m * np.array([v[0], v[1], 0.0])
        return lin - 0.5 * self.rho * self.cda * np.linalg.norm(v) * v
