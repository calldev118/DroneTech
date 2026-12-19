"""Quaternion attitude control and the three rate PIDs (book Sections 23.2-23.3).

Modelled on ArduPilot's AC_AttitudeControl (Copter 4.7):
  * a smooth attitude TARGET is moved towards the pilot's (or position controller's) wish by a
    jerk-limited command model (ATC_INPUT_TC, ATC_ACC_x_MAX); its rate is fed forward
  * the error between target and body is split into a THRUST-VECTOR part (roll, pitch) and a
    HEADING part (yaw), so tilting the thrust is never delayed by a yaw correction
  * each axis turns its angle error into a rate demand with the sqrt controller (ATC_ANG_x_P)
  * when the thrust vector is more than 30 deg off, yaw correction fades out (gone at 60 deg)
  * three PIDs turn rate errors into normalised roll, pitch and yaw outputs for the mixer
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ch04" / "rotations"))
from rotlib import q_mul, q_conj, q_rotate, q_from_axis_angle, q_normalize, euler_to_q, q_to_euler  # noqa: E402,E501
from .pid import PID                       # noqa: E402
from .shaping import sqrt_controller, shape_pos_vel_accel, shape_vel_accel, wrap_pi  # noqa: E402

UP = np.array([0.0, 0.0, -1.0])
THRUST_ERR = math.radians(30.0)            # AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD
RP_ACC_LIM = (math.radians(40), math.radians(720))
Y_ACC_LIM = (math.radians(10), math.radians(120))


def rot_vec(q):
    """Quaternion -> rotation vector (axis x angle), angle wrapped to +-pi (to_axis_angle)."""
    l = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if l < 1e-12:
        return np.zeros(3)
    return np.array(q[1:]) / l * wrap_pi(2 * math.atan2(l, q[0]))


def q_from_rot_vec(v):
    a = float(np.linalg.norm(v))
    return np.array([1.0, 0, 0, 0]) if a < 1e-12 else q_from_axis_angle(np.asarray(v) / a, a)


def thrust_vector_rotation_angles(q_target, q_body):
    """AC_AttitudeControl.cpp:1056-1103. Returns (error rotation vector [x, y, z] in body axes,
    thrust-vector correction quaternion, lean angle, thrust error angle)."""
    t_tgt = q_rotate(q_target, UP)
    t_body = q_rotate(q_body, UP)
    lean = math.acos(max(-1.0, min(1.0, float(UP @ t_body))))
    cross = np.cross(t_body, t_tgt)
    err_ang = math.acos(max(-1.0, min(1.0, float(t_body @ t_tgt))))
    n = np.linalg.norm(cross)
    axis = UP if (n < 1e-12 or err_ang < 1e-12) else cross / n
    axis_b = q_rotate(q_conj(q_body), axis)
    corr = q_from_axis_angle(axis_b, err_ang)
    rv = rot_vec(corr)
    heading = q_mul(q_mul(q_conj(corr), q_conj(q_body)), q_target)
    return np.array([rv[0], rv[1], rot_vec(heading)[2]]), corr, lean, err_ang


def thrust_heading_rotation_angles(q_target, q_body, yaw_lim):
    """Adds the yaw-error clamp (and moves the target with it) as AC_AttitudeControl does."""
    err, corr, lean, err_ang = thrust_vector_rotation_angles(q_target, q_body)
    if abs(err[2]) > yaw_lim:
        err[2] = max(-yaw_lim, min(yaw_lim, wrap_pi(err[2])))
        q_target = q_mul(q_mul(q_body, corr), q_from_axis_angle([0, 0, 1.0], err[2]))
    return err, q_target, lean, err_ang


def euler_rate_to_body(euler, euler_rate):
    phi, th, _ = euler
    dphi, dth, dpsi = euler_rate
    return np.array([dphi - math.sin(th) * dpsi,
                     math.cos(phi) * dth + math.sin(phi) * math.cos(th) * dpsi,
                     -math.sin(phi) * dth + math.cos(phi) * math.cos(th) * dpsi])


class AttitudeControl:
    def __init__(self, prm, dt):
        self.prm, self.dt = prm, dt
        ax = ("RLL", "PIT", "YAW")
        self.pid = [PID(prm[f"ATC_RAT_{a}_P"], prm[f"ATC_RAT_{a}_I"], prm[f"ATC_RAT_{a}_D"],
                        prm[f"ATC_RAT_{a}_IMAX"], prm[f"ATC_RAT_{a}_FLTT"],
                        prm[f"ATC_RAT_{a}_FLTE"], prm[f"ATC_RAT_{a}_FLTD"],
                        prm[f"ATC_RAT_{a}_FF"], prm[f"ATC_RAT_{a}_SMAX"],
                        prm.get("D_ON", "error")) for a in ax]
        self.ang_p = np.array([prm["ATC_ANG_RLL_P"], prm["ATC_ANG_PIT_P"], prm["ATC_ANG_YAW_P"]])
        self.acc_max = np.radians([prm["ATC_ACC_R_MAX"], prm["ATC_ACC_P_MAX"],
                                   prm["ATC_ACC_Y_MAX"]])
        self.tc = prm["ATC_INPUT_TC"]
        self.ff_on = bool(prm["ATC_RATE_FF_ENAB"])
        self.use_sqrt = prm.get("USE_SQRT", True)
        self.split = prm.get("THRUST_HEADING_SPLIT", True)    # False: plain quaternion error
        self.q_t = np.array([1.0, 0, 0, 0])
        self.w_t = np.zeros(3)          # target angular velocity (target frame), rad/s
        self.a_t = np.zeros(3)          # target angular acceleration (command model state)
        self.euler_rate_t = np.zeros(3)
        self.euler_acc_t = np.zeros(3)
        self.rate_sp = np.zeros(3)      # body-rate demand handed to the rate PIDs
        self.thrust_err = 0.0
        self.lean = 0.0
        self.ff_scalar = 1.0
        # yaw error clamp: min(inv_sqrt_controller(1/RAT_YAW_P, ANG_YAW_P, acc), 45 deg)
        a = min(max(self.acc_max[2] / 2, Y_ACC_LIM[0]), Y_ACC_LIM[1])
        rate = 1.0 / max(prm["ATC_RAT_YAW_P"], 1e-3)
        p = self.ang_p[2]
        lin = a / (p * p)
        inv = rate / p if rate <= a / p else rate * rate / (2 * a) + lin / 2
        self.yaw_lim = min(inv, math.radians(45))

    def reset(self, q_body):
        self.q_t = np.array(q_body, float)
        self.w_t[:] = 0
        self.a_t[:] = 0
        self.euler_rate_t[:] = 0
        self.euler_acc_t[:] = 0
        for p in self.pid:
            p.reset()

    # ---------------------------------------------------------------- inputs
    def input_euler_rp_yaw_rate(self, roll, pitch, yaw_rate):
        """Stabilize / AltHold: wanted roll and pitch angles (rad) and yaw rate (rad/s)."""
        dt = self.dt
        e = np.array(q_to_euler(self.q_t))
        if self.ff_on:
            for i, cmd in enumerate((roll, pitch)):
                err = wrap_pi(cmd - e[i])
                self.euler_acc_t[i] = shape_pos_vel_accel(
                    err, 0.0, 0.0, 0.0, self.euler_rate_t[i], self.euler_acc_t[i], 0.0, 0.0,
                    -self.acc_max[i], self.acc_max[i], self.acc_max[i] / self.tc, dt)
                self.euler_rate_t[i] += self.euler_acc_t[i] * dt
            self.euler_acc_t[2] = shape_vel_accel(yaw_rate, 0.0, self.euler_rate_t[2],
                                                  self.euler_acc_t[2], -self.acc_max[2],
                                                  self.acc_max[2], self.acc_max[2] / 0.05, dt)
            self.euler_rate_t[2] += self.euler_acc_t[2] * dt
            self.w_t = euler_rate_to_body(e, self.euler_rate_t)
        else:
            self.q_t = euler_to_q(roll, pitch, e[2] + yaw_rate * dt)
            self.w_t[:] = 0

    def input_thrust_vector_heading(self, thrust_ned, heading, heading_rate=0.0):
        """Position modes: point the thrust along thrust_ned (a vector, any length, pointing
        where the thrust should go, i.e. up and towards the wanted acceleration)."""
        dt = self.dt
        z_b = -np.asarray(thrust_ned, float)
        z_b /= np.linalg.norm(z_b)
        x_c = np.array([math.cos(heading), math.sin(heading), 0.0])
        y_b = np.cross(z_b, x_c)
        y_b /= np.linalg.norm(y_b)
        x_b = np.cross(y_b, z_b)
        from rotlib import dcm_to_q
        q_des = dcm_to_q(np.column_stack([x_b, y_b, z_b]))
        err, _, _, _ = thrust_vector_rotation_angles(q_des, self.q_t)
        if self.ff_on:
            for i in range(3):
                vel_des = heading_rate if i == 2 else 0.0
                self.a_t[i] = shape_pos_vel_accel(
                    err[i], vel_des, 0.0, 0.0, self.w_t[i], self.a_t[i], 0.0, 0.0,
                    -self.acc_max[i], self.acc_max[i], self.acc_max[i] / self.tc, dt)
                self.w_t[i] += self.a_t[i] * dt
        else:
            self.q_t = q_des
            self.w_t[:] = 0

    def input_rate_bf(self, rates):
        """Acro: wanted body rates (rad/s), approached with limited angular acceleration."""
        dt = self.dt
        for i in range(3):
            if self.acc_max[i] <= 0:                     # no acceleration limit: a raw step
                self.w_t[i] = rates[i]
                continue
            step = self.acc_max[i] * dt
            self.w_t[i] += max(-step, min(step, rates[i] - self.w_t[i]))

    # ---------------------------------------------------------------- the attitude loop
    def run(self, q_body, gyro):
        """attitude_controller_run_quat: body-rate demand from the target and the body."""
        dt = self.dt
        if self.split:
            err, self.q_t, self.lean, self.thrust_err = thrust_heading_rotation_angles(
                self.q_t, q_body, self.yaw_lim)
        else:                                       # one rotation for all three axes
            qe = q_mul(q_conj(q_body), self.q_t)
            err = rot_vec(qe if qe[0] >= 0 else -qe)
            _, _, self.lean, self.thrust_err = thrust_vector_rotation_angles(self.q_t, q_body)
        rate = np.zeros(3)
        for i in range(3):
            lo, hi = RP_ACC_LIM if i < 2 else Y_ACC_LIM
            if self.use_sqrt and self.acc_max[i] > 0:
                rate[i] = sqrt_controller(err[i], self.ang_p[i],
                                          min(max(self.acc_max[i] / 2, lo), hi), dt)
            else:
                rate[i] = self.ang_p[i] * err[i]
        ff = q_rotate(q_mul(q_conj(q_body), self.q_t), self.w_t)
        self.ff_scalar = 1.0
        if self.split and self.thrust_err > 2 * THRUST_ERR:
            rate[2] = gyro[2]
            self.ff_scalar = 0.0
        elif self.split and self.thrust_err > THRUST_ERR:
            s = 1.0 - (self.thrust_err - THRUST_ERR) / THRUST_ERR
            self.ff_scalar = s
            rate[:2] += ff[:2] * s
            rate[2] += ff[2]
            rate[2] = gyro[2] * (1 - s) + rate[2] * s
        else:
            rate += ff
        self.rate_sp = rate
        # move the target on with its own angular velocity
        self.q_t = q_normalize(q_mul(self.q_t, q_from_rot_vec(self.w_t * dt)))
        return rate

    # ---------------------------------------------------------------- the rate loop
    def rate_controller(self, gyro, limit):
        """Three PIDs, each told whether the mixer saturated its axis. Returns (out, ff)."""
        out, ff = np.zeros(3), np.zeros(3)
        for i, (p, lim) in enumerate(zip(self.pid, limit)):
            out[i] = p.update(self.rate_sp[i], gyro[i], self.dt, lim)
            ff[i] = p.ff()
        ff[2] *= self.ff_scalar
        return out, ff
