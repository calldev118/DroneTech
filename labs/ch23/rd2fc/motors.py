"""RD-2's motor output stage, modelled on ArduPilot's AP_MotorsMatrix (book Sections 23.4-23.5).

Three jobs, in this order:
  1. mix: roll, pitch, yaw and throttle demands -> a thrust share for each motor (0..1), with
     ArduPilot's priorities when they do not all fit (output_armed_stabilizing): roll and pitch
     first, yaw limited to what is left (but never below MOT_YAW_HEADROOM), throttle moved to
     make room, and limit flags raised so the integrators stop winding up
  2. compensate for the battery: demands are divided by lift_max, the share of full thrust the
     battery can still give (get_compensation_gain)
  3. linearise: invert the thrust curve thrust = (1 - e) a + e a^2 (MOT_THST_EXPO = e), then
     map 0..1 onto MOT_SPIN_MIN..MOT_SPIN_MAX (thrust_to_actuator)
The demands are ArduPilot's normalised units: roll = 1 moves each motor's thrust share by
+-0.5 (its roll factor), throttle = 1 is full thrust at full battery voltage.
"""
import math

import numpy as np


def factors(r, spin):
    """ArduPilot-style motor factors from rotor positions (FRD, m) and spins (+1 CCW): roll
    factor ~ -y, pitch ~ +x, yaw = spin, each scaled so the largest is 0.5
    (AP_MotorsMatrix::normalise_rpy_factors)."""
    r = np.asarray(r, float)
    roll, pitch, yaw = -r[:, 1], r[:, 0], np.asarray(spin, float)
    return (0.5 * roll / np.abs(roll).max(), 0.5 * pitch / np.abs(pitch).max(),
            0.5 * yaw / np.abs(yaw).max())


class Motors:
    def __init__(self, r, spin, expo=0.65, spin_min=0.15, spin_max=0.95, v_max=16.8,
                 v_min=13.2, yaw_headroom=200, comp=True):
        self.f_r, self.f_p, self.f_y = factors(r, spin)
        self.n = len(spin)
        self.expo, self.spin_min, self.spin_max = expo, spin_min, spin_max
        self.v_max, self.v_min, self.comp = v_max, v_min, comp
        self.yaw_headroom = yaw_headroom
        self.v_frac = 1.0
        self.limit = dict(roll=False, pitch=False, yaw=False, thr_low=False, thr_high=False)
        self.thrust_out = np.zeros(self.n)
        self.throttle_out = 0.0

    # ---- battery compensation (AP_Motors_Thrust_Linearization)
    def set_voltage(self, v_rest):
        """Resting battery voltage estimate (V). v_frac = V / MOT_BAT_VOLT_MAX, kept in range."""
        if not self.comp:
            self.v_frac = 1.0
            return
        v = min(max(v_rest, self.v_min), self.v_max)
        self.v_frac = v / self.v_max

    @property
    def lift_max(self):
        v, e = self.v_frac, self.expo
        return v * (1 - e) + e * v * v

    @property
    def gain(self):
        return 1.0 / self.lift_max

    # ---- thrust curve
    def actuator(self, thrust):
        """Thrust share (0..1, compensated) -> ESC command (duty) for each motor."""
        e, lm = self.expo, self.lift_max
        t = np.clip(np.asarray(thrust, float), 0.0, None)
        if abs(e) < 1e-6:
            ratio = lm * t
        else:
            ratio = ((e - 1) + np.sqrt((1 - e) ** 2 + 4 * e * lm * t)) / (2 * e)
        ratio = np.clip(ratio / self.v_frac, 0.0, 1.0)
        return self.spin_min + (self.spin_max - self.spin_min) * ratio

    # ---- the mixer (output_armed_stabilizing)
    def mix(self, roll, pitch, yaw, throttle, throttle_avg_max, airmode=False):
        g = self.gain
        rt, pt, yt = roll * g, pitch * g, yaw * g
        thr = throttle * g
        avg_max = throttle_avg_max * g
        lim = dict(roll=False, pitch=False, yaw=False, thr_low=False, thr_high=False)
        if thr <= 0:
            thr, lim["thr_low"] = 0.0, True
        if thr >= 1.0:
            thr, lim["thr_high"] = 1.0, True
        avg_max = min(max(avg_max, thr), 1.0)
        best = min(0.5, avg_max)                  # throttle giving the most room for control
        rp = rt * self.f_r + pt * self.f_p
        # how much yaw each motor can still take at that throttle
        yaw_allowed = 1.0
        for i in range(self.n):
            if self.f_y[i] == 0:
                continue
            here = best + rp[i]
            room = 1.0 - here if yt * self.f_y[i] > 0 else here
            yaw_allowed = min(yaw_allowed, max(room, 0.0) / abs(self.f_y[i]))
        yaw_allowed = max(yaw_allowed, self.yaw_headroom * 0.001)
        if abs(yt) > yaw_allowed:
            yt = math.copysign(yaw_allowed, yt)
            lim["yaw"] = True
        out = rp + yt * self.f_y
        lo, hi = out.min(), out.max()
        scale = 1.0
        if hi - lo > 1.0:
            scale = 1.0 / (hi - lo)
        if avg_max + lo < 0:
            scale = min(scale, -avg_max / lo)
        hi, lo = hi * scale, lo * scale
        best = -lo
        adj = thr - best
        if scale < 1.0:
            lim.update(roll=True, pitch=True, yaw=True)
            if adj > 0:
                lim["thr_high"] = True
            adj = 0.0
        else:
            if adj < 0:
                adj = 0.0                         # throttle cannot go lower without losing control
            elif adj > 1.0 - (best + hi):
                adj = 1.0 - (best + hi)
                lim["thr_high"] = True
        self.thrust_out = best + adj + scale * out
        self.throttle_out = (best + adj) / g
        self.limit = lim
        return self.actuator(self.thrust_out)
