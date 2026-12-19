"""The gyro RD-2's controller sees, and the filters that clean it (book Section 23.6).

A real gyro reads the body rate plus white noise plus vibration. Most of the vibration comes
from the rotors: a small imbalance shakes the frame once per revolution (the rotor frequency),
and each blade passing an arm gives a push twice per revolution for a two-blade propeller (the
blade-passage frequency). Both move with the rotor speed, so a filter that knows the rpm (from
ESC telemetry, ArduPilot INS_HNTCH_MODE 3, PX4 IMU_GYRO_DNF_EN) can follow them.

Gyro noise density is the ICM-42688-P datasheet value (Chapter 18). The vibration sizes are the
ASSUMED values of Chapter 21 (labs/ch21/rig/rig1dof.py): 0.05 rad/s per motor at the rotor
frequency and 0.20 rad/s at blade passage, at hover speed, growing with the square of the
rotor speed (an imbalance force is m e w^2).
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ch21"))
from filters.biquad import LowPass2p, Notch, LowPass1   # noqa: E402,F401  (ArduPilot ports)

GYRO_ND = math.radians(0.0028)       # rad/s per sqrt(Hz), ICM-42688-P (Chapter 18)
VIB_1X = 0.05                        # rad/s per motor at the rotor frequency, at hover: ASSUMED
VIB_2X = 0.20                        # rad/s per motor at blade passage, at hover: ASSUMED
BLADES = 2


class Gyro:
    """Body rates in, a vibrating noisy reading out. Call once per simulation step dt; the
    rotor phases integrate the true rotor speeds, so the vibration follows the rpm."""

    def __init__(self, dt, w_hover, n_motors=4, vib=1.0, seed=23, axes_gain=(1.0, 0.8, 0.3)):
        self.dt, self.w_hover, self.vib = dt, w_hover, vib
        rng = np.random.default_rng(seed)
        self.rng = rng
        self.phase = rng.uniform(0, 2 * math.pi, n_motors)
        # each motor shakes each axis with its own phase offset and size
        self.mix1 = rng.uniform(0.6, 1.0, (3, n_motors)) * np.array(axes_gain)[:, None]
        self.mix2 = rng.uniform(0.6, 1.0, (3, n_motors)) * np.array(axes_gain)[:, None]
        self.off1 = rng.uniform(0, 2 * math.pi, (3, n_motors))
        self.off2 = rng.uniform(0, 2 * math.pi, (3, n_motors))
        self.sigma = GYRO_ND * math.sqrt(0.5 / dt)

    def read(self, w_body, om_rotor):
        om = np.maximum(np.asarray(om_rotor, float), 0.0)
        self.phase = (self.phase + om * self.dt) % (2 * math.pi)
        s = (om / self.w_hover) ** 2 * self.vib
        v1 = VIB_1X * s * np.sin(self.phase + self.off1)
        v2 = VIB_2X * s * np.sin(BLADES * self.phase + self.off2)
        vib = 0.5 * ((self.mix1 * v1).sum(axis=1) + (self.mix2 * v2).sum(axis=1))
        return np.asarray(w_body) + vib + self.sigma * self.rng.standard_normal(3)


class GyroFilter:
    """ArduPilot's gyro chain at the sensor rate fs: harmonic notches (optional) and then the
    second-order low-pass INS_GYRO_FILTER. Notch modes:
        None            no notch
        ('fixed', f)    one notch per harmonic at f, 2f (INS_HNTCH_MODE 0)
        'rpm'           one notch per motor per harmonic, centred on each motor's own speed
                        (INS_HNTCH_MODE 3 with INS_HNTCH_OPTS bit 1, per-motor notches)
    Harmonics: 1 (rotor) and 2 (blade passage), like INS_HNTCH_HMNCS = 3 (bits 0 and 1)."""

    def __init__(self, fs, lpf_hz=20.0, notch=None, bw_ratio=0.5, att_db=40.0, n_motors=4,
                 f_min=40.0, harmonics=(1, 2)):
        self.fs, self.lpf_hz, self.mode = fs, lpf_hz, notch
        self.lpf = [LowPass2p(fs, lpf_hz) for _ in range(3)] if lpf_hz else None
        self.bw_ratio, self.att_db, self.f_min = bw_ratio, att_db, f_min
        self.harm = harmonics
        self.notches = []
        if notch is not None and notch != "rpm":
            f0 = notch[1]
            for h in harmonics:
                self.notches.append([Notch(fs, h * f0, h * f0 * bw_ratio, att_db) for _ in range(3)])
        self.n_motors = n_motors
        self.k = 0

    def _rpm_notches(self, om_rotor):
        """Rebuild per-motor notches from the rotor speeds (ArduPilot updates them at the loop
        rate; here every 4th sample), keeping their filter states."""
        f_rot = np.maximum(np.asarray(om_rotor) / (2 * math.pi), self.f_min)
        new = []
        for m in range(self.n_motors):
            for h in self.harm:
                f = min(h * f_rot[m], 0.45 * self.fs)
                row = [Notch(self.fs, f, f * self.bw_ratio, self.att_db) for _ in range(3)]
                new.append(row)
        if self.notches and len(self.notches) == len(new):
            for old, nw in zip(self.notches, new):
                for o, n in zip(old, nw):
                    n.w1, n.w2, n.started = o.w1, o.w2, o.started
        self.notches = new

    def apply(self, g, om_rotor=None):
        if self.mode == "rpm" and (self.k % 4 == 0 or not self.notches):
            self._rpm_notches(om_rotor)
        self.k += 1
        y = np.array(g, float)
        for row in self.notches:
            y = np.array([row[i].apply(y[i]) for i in range(3)])
        if self.lpf:
            y = np.array([self.lpf[i].apply(y[i]) for i in range(3)])
        return y
