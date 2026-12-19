"""RD-2 as the advanced controllers see it: mass, inertia, the mixer (rotor thrusts <-> total
thrust and body moments) and the thrust -> duty map, all taken from Chapter 20's model."""
import numpy as np

from quadsim import model as MD

RD = MD.RD
P0 = MD.Params()
MASS = RD.MASS                               # 1.8976 kg
G = RD.G
INERTIA = RD.INERTIA.copy()                  # kg m^2, with the small Ixz product
J = np.diag(np.diag(INERTIA))                # what the controllers use (Ixz ignored)
R_HUB, SPIN = RD.rotor_positions()           # rotor hubs (FRD, m) and spins (+1 CCW)
C_YAW = RD.C_YAW                             # yaw moment per newton of thrust, 0.0163 m
TAU_M = RD.TAU_MOTOR                         # motor (rotor speed) time constant, 0.086 s

# mixer: [T, Mx, My, Mz] = B @ f, rotor thrusts f in N. A thrust f along -z at hub r gives
# M = r x (0, 0, -f) = (-ry f, rx f, 0); the motor's reaction adds spin * C_YAW * f in yaw.
B = np.vstack([np.ones(4), -R_HUB[:, 1], R_HUB[:, 0], SPIN * C_YAW])
B_INV = np.linalg.inv(B)

_duty, _thrust, _w = MD.thrust_map(P0)       # steady thrust per rotor against duty
F_MAX = float(_thrust[-1])                   # 9.94 N per rotor at half charge (14.98 V)
F_HOVER = MASS * G / 4                       # 4.65 N


def duty_for_thrust(f):
    """Steady-state duty for rotor thrusts f (N): Chapter 23's thrust linearisation."""
    return np.interp(np.clip(f, 0.0, F_MAX), _thrust, _duty)


def thrust_of_speed(om):
    return RD.K_T * om * om


def allocate(T, M, f_min=0.0, f_max=None):
    """Rotor thrusts for total thrust T (N) and moments M (N m). If a rotor would leave
    [f_min, f_max], yaw is given up first, then roll and pitch are scaled (like the
    priorities of Chapter 23's mixer)."""
    f_max = F_MAX if f_max is None else f_max
    f = B_INV @ np.array([T, M[0], M[1], M[2]])
    if f.min() >= f_min and f.max() <= f_max:
        return f
    f_ry = B_INV @ np.array([T, M[0], M[1], 0.0])          # drop yaw
    if f_ry.min() >= f_min and f_ry.max() <= f_max:
        d = f - f_ry                                        # the yaw part alone
        s = 1.0
        for fi, di in zip(f_ry, d):
            if di > 0:
                s = min(s, (f_max - fi) / di)
            elif di < 0:
                s = min(s, (f_min - fi) / di)
        return f_ry + max(s, 0.0) * d
    f_t = B_INV @ np.array([T, 0.0, 0.0, 0.0])
    d = f_ry - f_t
    s = 1.0
    for fi, di in zip(f_t, d):
        if di > 0:
            s = min(s, (f_max - fi) / di)
        elif di < 0:
            s = min(s, (f_min - fi) / di)
    return np.clip(f_t + max(s, 0.0) * d, f_min, f_max)


def dcm(q):
    return MD._dcm(q)


class Mixer:
    """Any multirotor: rotor hubs r (n x 3, FRD), spins (+1 CCW), the steady thrust map, and
    which rotors the controller believes work (ok). allocate() solves B f = [T, Mx, My, Mz]
    with 0 <= f <= f_max by weighted least squares: thrust, roll and pitch first, yaw last
    (the priorities of Chapter 23's mixer; PX4's allocator does the same with CA_FAILURE_MODE
    removing a failed motor from B)."""

    def __init__(self, r, spin, P=None, ok=None):
        from quadsim import model as MD
        self.r, self.spin = np.asarray(r, float), np.asarray(spin, float)
        self.n = len(self.spin)
        self.B = np.vstack([np.ones(self.n), -self.r[:, 1], self.r[:, 0], self.spin * C_YAW])
        P = P or MD.Params(r=self.r, spin=self.spin)
        d, T, _ = MD.thrust_map(P)
        self._d, self._T = d, T
        self.f_max = float(T[-1])
        self.ok = np.ones(self.n) if ok is None else np.asarray(ok, float)

    def duty(self, f):
        return np.interp(np.clip(f, 0.0, self.f_max), self._T, self._d)

    def allocate(self, T, M, w=(1.0, 3.0, 3.0, 0.1)):
        from scipy.optimize import lsq_linear
        use = self.ok > 0
        Bu = self.B[:, use]
        b = np.array([T, M[0], M[1], M[2]])
        f = np.zeros(self.n)
        x = np.linalg.lstsq(Bu, b, rcond=None)[0]
        if x.min() >= 0 and x.max() <= self.f_max and np.allclose(Bu @ x, b, atol=1e-6):
            f[use] = x
            return f
        W = np.diag(w)
        f[use] = lsq_linear(W @ Bu, W @ b, bounds=(0.0, self.f_max), method="bvls").x
        return f


def hex_frame(arm=RD.R_ARM, z=None):
    """RD-2 as a hexacopter (Section 24.7): same arms, motors and propellers, six rotors at
    30 + 60 k degrees, spins alternating (+ - + - + -, 'PNPNPN'). Motor 1 is front-right."""
    z = R_HUB[0, 2] if z is None else z
    ang = np.radians(30.0 + 60.0 * np.arange(6))
    r = np.column_stack([arm * np.cos(ang), arm * np.sin(ang), np.full(6, z)])
    spin = np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
    return r, spin
