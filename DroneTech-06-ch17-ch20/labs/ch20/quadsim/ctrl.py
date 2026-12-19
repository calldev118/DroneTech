"""A basic cascaded controller so the simulator can fly (a placeholder: Chapter 23 builds the
real one and tunes it). Position -> velocity -> acceleration -> attitude -> rate -> moments,
then the allocator turns [T, Mx, My, Mz] into rotor thrusts and a thrust map into ESC duties.
"""
import math

import numpy as np

from .model import G_NED, Params, thrust_map, cross
from . import alloc
from rotlib import q_to_dcm, q_mul, q_conj, dcm_to_q  # noqa: E402  (path set by model.py)


class Cascade:
    def __init__(self, P=None, rate_hz=500.0, method="px4", airmode=0, t_max=None,
                 kp_pos=0.6, kp_vel=1.2, ki_vel=0.3, kp_att=4.0, kp_rate=(9.0, 9.0, 3.5),
                 ki_rate=(3.0, 3.0, 1.0), kd_rate=(0.12, 0.12, 0.0), tilt_max=35.0,
                 v_max=5.0, v_up=2.5, v_down=1.5, yaw_rate_max=1.0, spool_s=0.5,
                 ok_known=None):
        self.P = P or Params()
        self.dt = 1.0 / rate_hz
        duty, thrust, _ = thrust_map(self.P)
        self.duty_tab, self.thrust_tab = duty, thrust
        t_max = thrust[-1] if t_max is None else t_max
        self.B = alloc.effectiveness(self.P.r, self.P.spin, self.P.k_q / self.P.k_t)
        self.alloc = alloc.Allocator(self.B, 0.05 * t_max, t_max, method, airmode, ok_known)
        self.kp_pos, self.kp_vel, self.ki_vel, self.kp_att = kp_pos, kp_vel, ki_vel, kp_att
        self.kp_rate, self.ki_rate = np.array(kp_rate), np.array(ki_rate)
        self.kd_rate = np.array(kd_rate)
        self.tilt_max, self.v_max = math.radians(tilt_max), v_max
        self.v_up, self.v_down, self.yaw_rate_max = v_up, v_down, yaw_rate_max
        self.spool_s = spool_s     # like ArduPilot's MOT_SPOOL_TIME: duty ramps up after arming
        self.i_vel = np.zeros(3)
        self.i_rate = np.zeros(3)
        self.w_prev = np.zeros(3)
        self.log = {}
        self.inject = None        # t -> [dT, dMx, dMy, dMz] added at the mixer (system ID)

    def duty(self, thrust):
        return np.interp(thrust, self.thrust_tab, self.duty_tab)

    def thrust_and_attitude(self, a_sp, yaw_sp):
        """Desired thrust (N) and attitude quaternion that give acceleration a_sp (NED)."""
        f = self.P.mass * (a_sp - G_NED)                      # force the rotors must make
        # limit the tilt: keep the vertical part, shrink the horizontal part
        fh, fz = f[:2], f[2]
        fz = min(fz, -0.2 * self.P.mass * 9.8)
        h_max = abs(fz) * math.tan(self.tilt_max)
        if np.linalg.norm(fh) > h_max:
            fh = fh * h_max / np.linalg.norm(fh)
        f = np.array([fh[0], fh[1], fz])
        zb = -f / np.linalg.norm(f)                           # body z points opposite thrust
        xc = np.array([math.cos(yaw_sp), math.sin(yaw_sp), 0.0])
        yb = cross(zb, xc)
        yb /= np.linalg.norm(yb)
        xb = cross(yb, zb)
        return np.linalg.norm(f), dcm_to_q(np.column_stack([xb, yb, zb]))

    def rate_loop(self, w, w_sp, thrust, q_dt):
        e = w_sp - w
        self.i_rate = np.clip(self.i_rate + e * q_dt, -0.5, 0.5)
        dw = (w - self.w_prev) / q_dt
        self.w_prev = w.copy()
        I = self.P.inertia
        alpha = self.kp_rate * e + self.ki_rate * self.i_rate - self.kd_rate * dw   # rad/s^2
        m = I @ alpha + cross(w, I @ w)
        return np.concatenate([[thrust], m])

    def __call__(self, t, x, sp):
        """sp: dict with 'pos' (NED) or 'vel', optional 'yaw', or 'att' + 'thrust', or 'rate'."""
        p, v, q, w = x[0:3], x[3:6], x[6:10], x[10:13]
        yaw_sp = sp.get("yaw", 0.0)
        if "rate" in sp:
            cmd = self.rate_loop(w, np.asarray(sp["rate"]), sp.get("thrust", self.P.mass * 9.807),
                                 self.dt)
        else:
            if "att" in sp:
                q_sp, thrust = sp["att"], sp.get("thrust", self.P.mass * 9.807)
            else:
                if "pos" in sp:
                    v_sp = self.kp_pos * (np.asarray(sp["pos"]) - p)
                    n = np.linalg.norm(v_sp[:2])
                    if n > self.v_max:
                        v_sp[:2] *= self.v_max / n
                    v_sp[2] = np.clip(v_sp[2], -self.v_up, self.v_down)
                else:
                    v_sp = np.asarray(sp["vel"], float)
                e_v = v_sp - v
                self.i_vel = np.clip(self.i_vel + e_v * self.dt, -8, 8)
                a_sp = self.kp_vel * e_v + self.ki_vel * self.i_vel + sp.get("acc", 0.0)
                thrust, q_sp = self.thrust_and_attitude(a_sp, yaw_sp)
            # attitude error as a rotation vector in body axes (quaternion form, Chapter 4)
            qe = q_mul(q_conj(q), q_sp)
            if qe[0] < 0:
                qe = -qe
            w_sp = self.kp_att * 2 * qe[1:]
            w_sp = np.clip(w_sp, -3.5, 3.5)
            w_sp[2] = np.clip(w_sp[2], -self.yaw_rate_max, self.yaw_rate_max)
            # tilt the thrust down when the attitude is far off (keeps altitude honest)
            zb = q_to_dcm(q)[:, 2]
            zb_sp = q_to_dcm(q_sp)[:, 2]
            thrust *= max(0.0, float(zb @ zb_sp))
            cmd = self.rate_loop(w, w_sp, thrust, self.dt)
        if self.inject is not None:          # like ArduCopter SystemID, SID_AXIS 10-13
            cmd = cmd + np.asarray(self.inject(t))
        t_rot = self.alloc(cmd)
        self.log = dict(cmd=cmd, t_rot=t_rot)
        u = self.duty(t_rot)
        if t < self.spool_s:
            u = np.minimum(u, 0.1 + 0.9 * t / self.spool_s)
        return u
