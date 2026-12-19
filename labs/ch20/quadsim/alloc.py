"""Mixer and control allocation (book Section 20.4).

The effectiveness matrix B turns rotor thrusts t (N, one per rotor) into what the airframe feels:
    [T, Mx, My, Mz] = B t,   T = total thrust (N), M = roll, pitch, yaw moments (N m), FRD.
Each rotor's column is [1, -y_i, x_i, s_i c]: thrust adds, the lever arms make roll and pitch,
and the drag torque (c = Q/T, s = +1 for CCW) makes yaw. Allocation goes the other way.

Three allocators:
  * pinv     B+ (Moore-Penrose pseudo-inverse) and nothing else: can ask for impossible thrusts
  * clip     B+ then clip each rotor to its limits (what a naive mixer does)
  * px4      a Python port of PX4's ControlAllocationSequentialDesaturation (v1.18,
             src/lib/control_allocation/...): desaturate with thrust, then roll/pitch, then yaw,
             with the airmode options MC_AIRMODE 0, 1, 2.
"""
import math

import numpy as np
from scipy.optimize import linprog

AXES = ("T", "Mx", "My", "Mz")


def ring(n, radius, spins, start_deg, z=0.0):
    """n rotors equally spaced on a circle; angle measured from +x towards +y (right)."""
    ang = np.radians(start_deg + 360.0 / n * np.arange(n))
    r = np.column_stack([radius * np.cos(ang), radius * np.sin(ang), np.full(n, z)])
    return r, np.array(spins, dtype=float)


def frame(name, radius=0.225, z=0.0):
    """Rotor positions (FRD, m) and spins (+1 CCW) for common layouts, numbered round the ring."""
    if name == "quadx":                      # ring order: FR, RR, RL, FL
        return ring(4, radius, [+1, -1, +1, -1], 45.0, z)
    if name == "hexx":                       # alternating spins: P N P N P N
        return ring(6, radius, [+1, -1, +1, -1, +1, -1], 30.0, z)
    if name == "hexppnnpn":                  # the 'PPNNPN' order of Du et al. (2015)
        return ring(6, radius, [+1, +1, -1, -1, +1, -1], 30.0, z)
    if name == "octox":
        return ring(8, radius, [+1, -1] * 4, 22.5, z)
    raise ValueError(name)


def effectiveness(r, spin, c):
    """B (4 x n): rows T, Mx, My, Mz per newton of each rotor's thrust."""
    r = np.asarray(r)
    return np.vstack([np.ones(len(spin)), -r[:, 1], r[:, 0], spin * c])


def pinv(B, ok=None):
    """Mixer matrix: B+ with failed rotors' columns removed (their rows are zero)."""
    ok = np.ones(B.shape[1], bool) if ok is None else np.asarray(ok, bool)
    mix = np.zeros((B.shape[1], B.shape[0]))
    mix[ok] = np.linalg.pinv(B[:, ok])
    return mix


class Allocator:
    """Allocate [T, Mx, My, Mz] to rotor thrusts between t_min and t_max (N)."""

    def __init__(self, B, t_min, t_max, method="px4", airmode=0, ok=None):
        self.B, self.method, self.airmode = B, method, airmode
        self.n = B.shape[1]
        self.ok = np.ones(self.n, bool) if ok is None else np.asarray(ok, bool)
        self.t_min = np.where(self.ok, t_min, 0.0)
        self.t_max = np.where(self.ok, t_max, 0.0)
        self.mix = pinv(B, self.ok)

    def __call__(self, cmd):
        cmd = np.asarray(cmd, float)
        if self.method == "pinv":
            return self.mix @ cmd
        if self.method == "clip":
            return np.clip(self.mix @ cmd, self.t_min, self.t_max)
        return np.clip(self._px4(cmd), self.t_min, self.t_max)

    # ---- PX4 sequential desaturation, ported line by line (thrust is positive here, so PX4's
    # 'increase_only' along its negative THRUST_Z column becomes 'reduce_only' along ours)
    def _gain(self, vec, sp):
        """PX4 computeDesaturationGain(): how far to slide along vec to undo saturation."""
        k_min = k_max = 0.0
        big = np.max(np.abs(vec))
        for i in range(self.n):
            # PX4 skips actuators with weak effectiveness (|vec| < 0.2 in its normalised units);
            # our columns are in newtons, so the test is relative to the largest entry
            if abs(vec[i]) < 0.2 * big or not self.ok[i]:
                continue
            for lim, bad in ((self.t_min[i], sp[i] < self.t_min[i]),
                             (self.t_max[i], sp[i] > self.t_max[i])):
                if bad:
                    k = (lim - sp[i]) / vec[i]
                    k_min, k_max = min(k_min, k), max(k_max, k)
        return k_min + k_max      # 'reduce the saturation as much as possible'

    def _desat(self, sp, vec, reduce_only=False):
        g = self._gain(vec, sp)
        if reduce_only and g > 0:
            return sp
        sp = sp + g * vec
        return sp + 0.5 * self._gain(vec, sp) * vec

    def _px4(self, cmd):
        m = self.mix
        no_yaw = m[:, [0, 1, 2]] @ cmd[[0, 1, 2]]
        if self.airmode == 2:                                    # roll, pitch and yaw airmode
            sp = no_yaw + m[:, 3] * cmd[3]
            sp = self._desat(sp, m[:, 0])
            return self._desat(sp, m[:, 3])
        if self.airmode == 1:                                    # roll and pitch airmode
            sp = self._desat(no_yaw, m[:, 0])
        else:                                                    # airmode off (PX4 default)
            sp = self._desat(no_yaw, m[:, 0], reduce_only=True)
            sp = self._desat(sp, m[:, 1])
            sp = self._desat(sp, m[:, 2])
        sp = sp + m[:, 3] * cmd[3]                               # mixYaw()
        t_max = self.t_max
        self.t_max = t_max + (t_max - self.t_min) * 0.15         # MINIMUM_YAW_MARGIN = 0.15
        sp = self._desat(sp, m[:, 3])
        self.t_max = t_max
        return self._desat(sp, m[:, 0], reduce_only=True)


def max_moment(B, t_min, t_max, direction, thrust, fix_yaw=0.0, ok=None):
    """Largest moment along a unit direction (in the Mx-My plane, or 3-D in Mx, My, Mz)
    reachable at total thrust `thrust`, by linear programming. Returns the size (N m)."""
    n = B.shape[1]
    ok = np.ones(n, bool) if ok is None else np.asarray(ok, bool)
    d = np.asarray(direction, float)
    bounds = [(t_min, t_max) if ok[i] else (0.0, 0.0) for i in range(n)]
    if d.size == 2:     # maximise a, subject to Mx = a dx, My = a dy, Mz = fix_yaw, T = thrust
        A_eq = np.vstack([np.append(B[0], 0), np.append(B[1], -d[0]), np.append(B[2], -d[1]),
                          np.append(B[3], 0)])
        b_eq = [thrust, 0, 0, fix_yaw]
    else:
        A_eq = np.vstack([np.append(B[0], 0)] + [np.append(B[k + 1], -d[k]) for k in range(3)])
        b_eq = [thrust, 0, 0, 0]
    c = np.zeros(n + 1)
    c[-1] = -1.0
    res = linprog(c, A_eq=A_eq, b_eq=b_eq, bounds=bounds + [(None, None)], method="highs")
    return res.x[-1] if res.status == 0 else float("nan")


def attainable_polygon(B, t_min, t_max, thrust, n_dir=180, ok=None, fix_yaw=0.0):
    """Boundary of the roll-pitch moments reachable at a given thrust (and yaw moment)."""
    th = np.linspace(0, 2 * math.pi, n_dir, endpoint=False)
    a = np.array([max_moment(B, t_min, t_max, (math.cos(t), math.sin(t)), thrust, fix_yaw, ok)
                  for t in th])
    return a * np.cos(th), a * np.sin(th)


def control_margin(B, t_min, t_max, thrust, ok=None, n_dir=400, seed=1):
    """Smallest moment (N m) available in every 3-D direction about hover: 0 means some
    direction cannot be pushed at all (a version of Du et al.'s 'degree of controllability')."""
    rng = np.random.default_rng(seed)
    d = rng.normal(size=(n_dir, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    # weight the yaw axis so all three axes count in comparable N m
    vals = [max_moment(B, t_min, t_max, di, thrust, ok=ok) for di in d]
    return float(np.nanmin(vals)) if not np.all(np.isnan(vals)) else float("nan")


if __name__ == "__main__":
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import rd2model as RD
    r, s = RD.rotor_positions()
    B = effectiveness(r, s, RD.C_YAW)
    np.set_printoptions(precision=4, suppress=True)
    print("RD-2 effectiveness B (rows T, Mx, My, Mz):\n", B)
    print("mixer B+ (columns T, Mx, My, Mz):\n", pinv(B))
