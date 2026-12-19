"""Position, velocity and altitude control (book Section 23.7), modelled on ArduPilot's
AC_PosControl (Copter 4.7, parameters PSC_NE_* and PSC_D_*).

Horizontal (north-east):  position P (sqrt controller)  ->  velocity PID  ->  acceleration
                          -> lean the thrust vector (limited by ATC_ANGLE_MAX)
Vertical (down):          position P (sqrt controller)  ->  velocity P  ->  acceleration PID
                          -> throttle = hover throttle - PID output, then angle boost
A jerk-limited command model (shape_pos_vel_accel) turns a wanted position into a smooth
moving target with velocity and acceleration feed-forward, so the loops only correct errors.
"""
import math

import numpy as np

from .pid import PID
from .shaping import (sqrt_controller, shape_pos_vel_accel, shape_pos_vel_accel_xy,
                      shape_vel_accel)

G = 9.80665


class PID2D:
    """AC_PID_2D in miniature: two PIDs sharing gains, D on the filtered error."""

    def __init__(self, kp, ki, kd, imax, flte, fltd):
        self.x = PID(kp, ki, kd, imax, 0.0, flte, fltd)
        self.y = PID(kp, ki, kd, imax, 0.0, flte, fltd)
        self.imax = imax

    def update(self, target, meas, dt, limit=False):
        out = np.array([self.x.update(target[0], meas[0], dt, limit),
                        self.y.update(target[1], meas[1], dt, limit)])
        i = np.array([self.x.integ, self.y.integ])           # 2-D integrator length limit
        n = np.linalg.norm(i)
        if n > self.imax:
            self.x.integ, self.y.integ = i * self.imax / n
        return out

    def reset(self):
        self.x.reset()
        self.y.reset()


class PosControl:
    def __init__(self, prm, dt, hover=0.35):
        self.prm, self.dt = prm, dt
        self.kp_ne, self.kp_d = prm["PSC_NE_POS_P"], prm["PSC_D_POS_P"]
        self.vel_ne = PID2D(prm["PSC_NE_VEL_P"], prm["PSC_NE_VEL_I"], prm["PSC_NE_VEL_D"],
                            prm["PSC_NE_VEL_IMAX"], prm["PSC_NE_VEL_FLTE"], prm["PSC_NE_VEL_FLTD"])
        self.vel_d_p = prm["PSC_D_VEL_P"]
        self.acc_d = PID(prm["PSC_D_ACC_P"], prm["PSC_D_ACC_I"], prm["PSC_D_ACC_D"],
                         prm["PSC_D_ACC_IMAX"], 0.0, prm["PSC_D_ACC_FLTE"], 0.0)
        self.angle_max = math.radians(prm["ATC_ANGLE_MAX"])
        self.jerk_ne, self.jerk_d = prm["PSC_NE_JERK"], prm["PSC_D_JERK"]
        self.v_ne_max, self.a_ne_max = prm["WP_SPD"], prm["WP_ACC"]
        self.v_up, self.v_dn, self.a_d_max = prm["PILOT_SPD_UP"], 1.5, prm["PILOT_ACC_Z"]
        self.hover = hover
        self.shaping = prm.get("SHAPING", True)
        self.reset(np.zeros(3), np.zeros(3))

    def reset(self, pos, vel):
        self.p_d = np.array(pos, float)       # desired (shaped) position, velocity, accel
        self.v_d = np.array(vel, float)
        self.a_d = np.zeros(3)
        self.vel_ne.reset()
        self.acc_d.reset()
        self.acc_d.integ = 0.0
        self.a_target = np.zeros(3)
        self.v_target = np.zeros(3)

    # ---- command model: move the desired state towards a destination
    def input_pos(self, dest):
        dt = self.dt
        dest = np.asarray(dest, float)
        if not self.shaping:
            self.p_d, self.v_d, self.a_d = dest.copy(), np.zeros(3), np.zeros(3)
            return
        self.a_d[:2] = shape_pos_vel_accel_xy(dest[:2], np.zeros(2), np.zeros(2), self.p_d[:2],
                                              self.v_d[:2], self.a_d[:2], self.v_ne_max,
                                              self.a_ne_max, self.jerk_ne, dt)
        self.a_d[2] = shape_pos_vel_accel(dest[2], 0.0, 0.0, self.p_d[2], self.v_d[2],
                                          self.a_d[2], -self.v_up, self.v_dn, -self.a_d_max,
                                          self.a_d_max, self.jerk_d, dt)
        self.p_d += self.v_d * dt + 0.5 * self.a_d * dt * dt
        self.v_d += self.a_d * dt

    def input_vel_d(self, climb):
        """AltHold: the pilot's climb rate (m/s, up positive) moves the desired height
        (input_vel_accel_D: the desired velocity is shaped with the acceleration and jerk
        limits, and the desired position integrates it)."""
        dt = self.dt
        vd = min(max(-climb, -self.v_up), self.v_dn)
        self.p_d[2] += self.v_d[2] * dt + 0.5 * self.a_d[2] * dt * dt
        self.v_d[2] += self.a_d[2] * dt
        self.a_d[2] = shape_vel_accel(vd, 0.0, self.v_d[2], self.a_d[2], -self.a_d_max,
                                      self.a_d_max, self.jerk_d, dt)

    # ---- the loops
    def update_ne(self, pos, vel):
        dt = self.dt
        err = self.p_d[:2] - pos[:2]
        n = np.linalg.norm(err)
        corr = np.zeros(2)
        if n > 1e-9:
            corr = err / n * sqrt_controller(n, self.kp_ne, self.a_ne_max, dt)
        v_t = corr + self.v_d[:2]
        a_t = self.vel_ne.update(v_t, vel[:2], dt) + self.a_d[:2]
        a_lim = G * math.tan(self.angle_max)
        na = np.linalg.norm(a_t)
        if na > a_lim:
            a_t *= a_lim / na
        self.v_target[:2], self.a_target[:2] = v_t, a_t
        return np.array([a_t[0], a_t[1], -G])        # direction the thrust should point

    def update_d(self, pos, vel, acc_d_meas, limit_low=False, limit_high=False):
        dt = self.dt
        v_t = sqrt_controller(self.p_d[2] - pos[2], self.kp_d, self.a_d_max, dt) + self.v_d[2]
        a_t = self.vel_d_p * (v_t - vel[2]) + self.a_d[2]
        lim = limit_high if a_t < acc_d_meas else limit_low
        out = self.acc_d.update(a_t, acc_d_meas, dt, lim)
        self.v_target[2], self.a_target[2] = v_t, a_t
        if self.hover > self.acc_d.imax:
            self.acc_d.imax = self.hover
        return self.hover - out                         # throttle (thrust share)
