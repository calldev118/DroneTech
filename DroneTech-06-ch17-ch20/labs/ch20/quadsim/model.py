"""The multirotor model: 6-DOF rigid body + rotors + motors + supply (book Section 20.2-20.5).

State vector x (17 numbers for a quad, 13 + n in general):
    x[0:3]   p    position, NED (m)
    x[3:6]   v    velocity, NED (m/s)
    x[6:10]  q    attitude quaternion [w, x, y, z], body FRD -> NED (Chapter 4)
    x[10:13] w    body rates p, q, r (rad/s), FRD
    x[13:]   om   rotor speeds (rad/s), always >= 0
Input u: ESC duty per motor, 0..1. Wind: NED air velocity (m/s).
"""
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ch04" / "rotations"))
import rd2model as RD  # noqa: E402
from rotlib import q_to_dcm, q_mul, q_normalize  # noqa: E402

G_NED = np.array([0.0, 0.0, RD.G])


@dataclass
class Params:
    """Everything the model needs. Defaults = RD-2 v3 (labs/ch20/rd2model.py)."""
    mass: float = RD.MASS
    inertia: np.ndarray = field(default_factory=lambda: RD.INERTIA.copy())
    r: np.ndarray = field(default_factory=lambda: RD.rotor_positions()[0])    # hubs, FRD, m
    spin: np.ndarray = field(default_factory=lambda: RD.rotor_positions()[1])  # +1 CCW
    k_t: float = RD.K_T          # N/(rad/s)^2
    k_q: float = RD.K_Q          # N m/(rad/s)^2
    c_z: float = RD.C_Z          # heave (inflow) coefficient, N s/(m rad)
    c_h: float = RD.C_H          # in-plane rotor drag, N s/(m rad)
    cda: np.ndarray = field(default_factory=lambda: np.array([RD.CDA_XY, RD.CDA_XY, RD.CDA_Z]))
    rho: float = RD.RHO
    j_rotor: float = RD.J_ROTOR
    kt: float = RD.KT            # motor torque constant, N m/A
    r_motor: float = RD.R_MOTOR
    k_comm: float = RD.K_COMM
    i0: float = RD.I0
    v_ocv: float = RD.V_OCV
    r_supply: float = RD.R_SUPPLY
    braking: bool = True         # ESC with active braking (complementary PWM)
    motor_ok: np.ndarray = None  # 1 = working, 0 = failed (prop stops)

    def __post_init__(self):
        self.n = len(self.spin)
        self.inv_inertia = np.linalg.inv(self.inertia)
        if self.motor_ok is None:
            self.motor_ok = np.ones(self.n)

    def copy(self, **changes):
        d = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in self.__dict__.items()
             if k not in ("n", "inv_inertia")}
        d.update(changes)
        return Params(**d)


def state0(p, n=4, w_rotor=RD.W_HOVER, q=(1.0, 0, 0, 0), v=(0, 0, 0)):
    """A starting state: at position p (NED), level, rotors at w_rotor."""
    x = np.zeros(13 + n)
    x[0:3], x[3:6], x[6:10] = p, v, q
    x[13:] = w_rotor
    return x


def electrical(P, u, om):
    """Motor currents (A) and bus voltage (V) for duties u at rotor speeds om (Ch 13/14)."""
    e = om / RD.KV_RAD
    r = P.r_motor + P.k_comm * om
    v_bus = (P.v_ocv + P.r_supply * (u * e / r).sum()) / (1 + P.r_supply * (u * u / r).sum())
    i = (u * v_bus - e) / r
    if not P.braking:
        i = np.maximum(i, 0.0)
    return i * P.motor_ok, v_bus


def cross(a, b):
    """3-vector cross product (np.cross is slow for single vectors)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def _dcm(q):
    w, a, b, c = q
    return np.array([[1 - 2 * (b * b + c * c), 2 * (a * b - w * c), 2 * (a * c + w * b)],
                     [2 * (a * b + w * c), 1 - 2 * (a * a + c * c), 2 * (b * c - w * a)],
                     [2 * (a * c - w * b), 2 * (b * c + w * a), 1 - 2 * (a * a + b * b)]])


def forces(P, x, u, wind=np.zeros(3), full=True):
    """Everything the rigid body feels (body FRD). full=False returns only what deriv needs."""
    v, q, w = x[3:6], x[6:10], x[10:13]
    om = np.maximum(x[13:], 0.0)
    R = _dcm(q)
    v_air = R.T @ (v - wind)                          # body-frame air-relative velocity
    rx, ry, rz = P.r[:, 0], P.r[:, 1], P.r[:, 2]
    vx = v_air[0] + w[1] * rz - w[2] * ry              # each hub's velocity: v + w x r
    vy = v_air[1] + w[2] * rx - w[0] * rz
    vz = v_air[2] + w[0] * ry - w[1] * rx
    thrust = np.maximum(P.k_t * om * om + P.c_z * om * vz, 0.0)    # N, along -z
    fx = -P.c_h * om * vx                              # rotor (momentum / H-force) drag
    fy = -P.c_h * om * vy
    fz = -thrust
    i, v_bus = electrical(P, u, om)                    # motors and supply (Ch 13 / 14)
    q_shaft = P.kt * (i - P.i0 * np.tanh(om / 20.0))   # motor torque on the shaft, N m
    om_dot = (q_shaft - P.k_q * om * om) / P.j_rotor
    f_body = -0.5 * P.rho * P.cda * np.linalg.norm(v_air) * v_air
    F = np.array([fx.sum(), fy.sum(), fz.sum()]) + f_body
    M = np.array([(ry * fz - rz * fy).sum(), (rz * fx - rx * fz).sum(),
                  (rx * fy - ry * fx).sum() + (P.spin * q_shaft).sum()])   # + motor reaction
    h_rot = np.array([0.0, 0.0, -P.j_rotor * (P.spin * om).sum()])   # spinning rotors' momentum
    if not full:
        return R, F, M, om_dot, h_rot
    return dict(R=R, F=F, M=M, thrust=thrust, i=i, v_bus=v_bus, om_dot=om_dot, f_body=f_body,
                f_rot=F - f_body, h_rot=h_rot, v_air=v_air, q_shaft=q_shaft)


def deriv(P, x, u, wind=np.zeros(3)):
    """dx/dt: Newton for the centre of mass, Euler for the rotation (Section 20.2)."""
    R, F, M, om_dot, h_rot = forces(P, x, u, wind, full=False)
    w = x[10:13]
    qw, qx, qy, qz = x[6:10]
    dx = np.empty_like(x)
    dx[0:3] = x[3:6]                                              # p' = v
    dx[3:6] = G_NED + R @ F / P.mass                              # v' = g + R F / m
    dx[6:10] = 0.5 * np.array([-qx * w[0] - qy * w[1] - qz * w[2],  # q' = q (x) [0, w] / 2
                               qw * w[0] + qy * w[2] - qz * w[1],
                               qw * w[1] - qx * w[2] + qz * w[0],
                               qw * w[2] + qx * w[1] - qy * w[0]])
    dx[10:13] = P.inv_inertia @ (M - cross(w, P.inertia @ w + h_rot))   # Euler's equation
    dx[13:] = np.where(P.motor_ok > 0, om_dot, -x[13:] / 0.05)    # a failed rotor stops
    return dx


def accel_body(P, x, u, wind=np.zeros(3)):
    """What an ideal accelerometer reads (specific force, body FRD, m/s^2)."""
    return forces(P, x, u, wind)["F"] / P.mass


def rk4(P, x, u, wind, dt):
    k1 = deriv(P, x, u, wind)
    k2 = deriv(P, x + 0.5 * dt * k1, u, wind)
    k3 = deriv(P, x + 0.5 * dt * k2, u, wind)
    k4 = deriv(P, x + dt * k3, u, wind)
    x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    x[6:10] = q_normalize(x[6:10])
    return x


def euler(P, x, u, wind, dt):
    x = x + dt * deriv(P, x, u, wind)
    x[6:10] = q_normalize(x[6:10])
    return x


def thrust_map(P=None, n_pts=200):
    """Steady thrust per rotor (N) against duty, all rotors equal, hovering air.
    Controllers invert it (thrust -> duty): Chapter 23 calls this thrust linearisation."""
    P = P or Params()
    duty = np.linspace(0.0, 1.0, n_pts)
    w = np.array([RD.motor_steady(d, P.n) for d in duty])
    return duty, P.k_t * w * w, w


if __name__ == "__main__":
    P = Params()
    x = state0([0, 0, -10])
    u = np.full(4, RD.U_HOVER)
    dx = deriv(P, x, u)
    print("hover check: v' =", np.round(dx[3:6], 4), " w' =", np.round(dx[10:13], 5),
          " om' =", np.round(dx[13:], 2))
    f = forces(P, x, u)
    print(f"thrust {f['thrust'].round(3)} N, current {f['i'].round(2)} A, bus {f['v_bus']:.2f} V")
