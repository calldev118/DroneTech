"""ArduPilot's command-shaping helpers (libraries/AP_Math/control.cpp, Copter 4.7), in Python.

sqrt_controller: P near the target, constant deceleration far from it, so the drone brakes as
hard as it is allowed to and arrives without overshoot (Section 23.3).
shape_pos_vel_accel: a jerk-limited "command model". It turns a jump in the wanted angle or
position into a smooth target that the controller can follow (Sections 23.3 and 23.7). The
attitude controller uses it with k_v = 1/ATC_INPUT_TC and jerk = ATC_ACC_x_MAX/ATC_INPUT_TC.
"""
import math

import numpy as np


def sqrt_controller(error, p, accel_max, dt=0.0):
    """control.cpp:544-579. Linear within accel_max/p^2 of the target, square root beyond."""
    if accel_max <= 0.0:
        rate = error * p
    elif p == 0.0:
        rate = math.copysign(math.sqrt(2.0 * accel_max * abs(error)), error) if error else 0.0
    else:
        linear = accel_max / (p * p)
        if error > linear:
            rate = math.sqrt(2.0 * accel_max * (error - linear / 2.0))
        elif error < -linear:
            rate = -math.sqrt(2.0 * accel_max * (-error - linear / 2.0))
        else:
            rate = error * p
    if dt > 0.0:                              # never overshoot within a single step
        lim = abs(error) / dt
        rate = max(-lim, min(lim, rate))
    return rate


def sqrt_controller_accel(error, rate_cmd, rate_state, p, accel_max):
    """control.cpp:642: rate of change of the sqrt_controller output while closing in."""
    if rate_cmd * rate_state <= 0:
        return 0.0
    if accel_max <= 0:
        return -p * rate_state
    if p <= 0:
        return 0.0 if rate_cmd == 0 else -(accel_max / abs(rate_cmd)) * rate_state
    if abs(error) <= accel_max / (p * p):
        return -p * rate_state
    return 0.0 if rate_cmd == 0 else -(accel_max / abs(rate_cmd)) * rate_state


def shape_accel(accel_desired, accel, jerk_max, dt):
    """Move accel towards accel_desired no faster than jerk_max."""
    step = jerk_max * dt
    return accel + max(-step, min(step, accel_desired - accel))


def shape_pos_vel_accel(pos_des, vel_des, acc_des, pos, vel, acc, vel_min, vel_max, acc_min,
                        acc_max, jerk_max, dt, limit_total=True):
    """control.cpp shape_pos_vel_accel (1-D). Returns the new, jerk-limited acceleration."""
    err = pos_des - pos
    acc_lim = -acc_min if err > 0 else acc_max
    k_v = jerk_max / acc_lim
    vel_corr = vel - vel_des
    cmd = sqrt_controller(err, k_v, acc_lim, dt)
    cmd += sqrt_controller_accel(err, cmd, vel_corr, k_v, acc_lim) / k_v
    if vel_min < 0:
        cmd = max(cmd, vel_min)
    if vel_max > 0:
        cmd = min(cmd, vel_max)
    vel_t = vel_des + cmd
    if limit_total:
        if vel_min < 0:
            vel_t = max(vel_t, vel_min)
        if vel_max > 0:
            vel_t = min(vel_t, vel_max)
    a = min(max((vel_t - vel) * k_v, acc_min), acc_max) + acc_des
    if limit_total:
        a = min(max(a, acc_min), acc_max)
    return shape_accel(a, acc, jerk_max, dt)


def shape_vel_accel(vel_des, acc_des, vel, acc, acc_min, acc_max, jerk_max, dt):
    """control.cpp shape_vel_accel (1-D): follow a wanted velocity with limited accel/jerk."""
    err = vel_des - vel
    kpa = jerk_max / acc_max if err > 0 else jerk_max / (-acc_min)
    a = min(max(sqrt_controller(err, kpa, jerk_max, dt), acc_min), acc_max) + acc_des
    a = min(max(a, acc_min), acc_max)
    return shape_accel(a, acc, jerk_max, dt)


def shape_pos_vel_accel_xy(pos_des, vel_des, acc_des, pos, vel, acc, vel_max, acc_max,
                           jerk_max, dt):
    """2-D version: the same law along the direction of the position error (ArduPilot's xy
    form limits the vector lengths; this is a compact equivalent)."""
    pos_des, vel_des, acc_des = map(np.asarray, (pos_des, vel_des, acc_des))
    err = pos_des - pos
    k_v = jerk_max / acc_max
    n = np.linalg.norm(err)
    u = err / n if n > 1e-9 else np.zeros(2)
    vel_corr = vel - vel_des
    s = sqrt_controller(n, k_v, acc_max, dt)
    s += sqrt_controller_accel(n, s, float(vel_corr @ u), k_v, acc_max) / k_v
    cmd = s * u
    vel_t = vel_des + cmd
    sp = np.linalg.norm(vel_t)
    if vel_max > 0 and sp > vel_max:
        vel_t *= vel_max / sp
    a = (vel_t - vel) * k_v
    na = np.linalg.norm(a)
    if na > acc_max:
        a *= acc_max / na
    a = a + acc_des
    na = np.linalg.norm(a)
    if na > acc_max:
        a *= acc_max / na
    d = a - acc
    nd = np.linalg.norm(d)
    if nd > jerk_max * dt:
        d *= jerk_max * dt / nd
    return acc + d


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
