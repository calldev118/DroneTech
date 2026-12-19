"""rotlib — a small rotation library for drone work (book Chapter 4, Lab 4.1).

Conventions (the same as PX4, ArduPilot and MAVLink):
  * World frame NED (x North, y East, z Down); body frame FRD
    (x Forward, y Right, z Down).
  * Euler angles are aerospace Z-Y-X ("3-2-1"): yaw psi about z, then pitch
    theta about the new y, then roll phi about the newest x.
  * A rotation matrix R (a direction cosine matrix, DCM) turns body-frame
    vectors into NED vectors:  v_ned = R @ v_body.
    R = Rz(yaw) @ Ry(pitch) @ Rx(roll).
  * Quaternions are Hamilton quaternions stored scalar first:
    q = [w, x, y, z] = [cos(a/2), sin(a/2) * axis].  They rotate body to NED,
    like R:  v_ned = q * v_body * conj(q).  MAVLink's ATTITUDE_QUATERNION
    sends them in the same order (q1 = w).
All angles are in radians.  Only NumPy is needed.
"""
import numpy as np


# ---------------------------------------------------------------- matrices
def rot_x(a):
    """Rotation matrix for an angle a about the x axis (right-hand rule)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def skew(v):
    """Matrix S with S @ u == cross(v, u)."""
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def euler_to_dcm(roll, pitch, yaw):
    """Body-to-NED rotation matrix from Z-Y-X Euler angles."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def dcm_to_euler(R):
    """Z-Y-X Euler angles (roll, pitch, yaw) from a body-to-NED matrix.

    At pitch = +-90 deg (gimbal lock) roll and yaw cannot be separated; then
    roll is set to 0 and the whole turn is reported as yaw.
    """
    pitch = -np.arcsin(np.clip(R[2, 0], -1.0, 1.0))
    if abs(R[2, 0]) > 1 - 1e-9:                      # gimbal lock
        roll = 0.0
        yaw = np.arctan2(-R[0, 1], R[1, 1])
    else:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def axis_angle_to_dcm(axis, angle):
    """Rodrigues' formula: R = I + sin(a) K + (1 - cos(a)) K^2."""
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = skew(k)
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def is_rotation(R, tol=1e-9):
    """True if R is orthonormal with determinant +1."""
    return (np.allclose(R.T @ R, np.eye(3), atol=tol)
            and abs(np.linalg.det(R) - 1) < tol)


# ------------------------------------------------------------- quaternions
def q_mul(p, q):
    """Hamilton product p * q (apply q first, then p)."""
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw * qw - px * qx - py * qy - pz * qz,
        pw * qx + px * qw + py * qz - pz * qy,
        pw * qy - px * qz + py * qw + pz * qx,
        pw * qz + px * qy - py * qx + pz * qw])


def q_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_normalize(q):
    return np.asarray(q, float) / np.linalg.norm(q)


def q_canonical(q):
    """q and -q are the same rotation; return the one with w >= 0."""
    return -np.asarray(q) if q[0] < 0 else np.asarray(q)


def q_from_axis_angle(axis, angle):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.concatenate([[np.cos(angle / 2)], np.sin(angle / 2) * k])


def q_to_axis_angle(q):
    q = q_canonical(q_normalize(q))
    angle = 2 * np.arctan2(np.linalg.norm(q[1:]), q[0])
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0]), 0.0
    return q[1:] / np.sin(angle / 2), angle


def q_rotate(q, v):
    """Rotate vector v by unit quaternion q: q * [0, v] * conj(q)."""
    return q_mul(q_mul(q, np.concatenate([[0.0], v])), q_conj(q))[1:]


def q_to_dcm(q):
    w, x, y, z = q_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def dcm_to_q(R):
    """Quaternion from a rotation matrix (Shepperd's method: always uses the
    largest of w, x, y, z to avoid dividing by a small number)."""
    t = np.trace(R)
    cand = [t, R[0, 0], R[1, 1], R[2, 2]]
    i = int(np.argmax(cand))
    if i == 0:
        w = 0.5 * np.sqrt(1 + t)
        q = [w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
             (R[1, 0] - R[0, 1]) / (4 * w)]
    elif i == 1:
        x = 0.5 * np.sqrt(1 + 2 * R[0, 0] - t)
        q = [(R[2, 1] - R[1, 2]) / (4 * x), x, (R[0, 1] + R[1, 0]) / (4 * x),
             (R[0, 2] + R[2, 0]) / (4 * x)]
    elif i == 2:
        y = 0.5 * np.sqrt(1 + 2 * R[1, 1] - t)
        q = [(R[0, 2] - R[2, 0]) / (4 * y), (R[0, 1] + R[1, 0]) / (4 * y), y,
             (R[1, 2] + R[2, 1]) / (4 * y)]
    else:
        z = 0.5 * np.sqrt(1 + 2 * R[2, 2] - t)
        q = [(R[1, 0] - R[0, 1]) / (4 * z), (R[0, 2] + R[2, 0]) / (4 * z),
             (R[1, 2] + R[2, 1]) / (4 * z), z]
    return q_canonical(np.array(q))


def euler_to_q(roll, pitch, yaw):
    """Same rotation as euler_to_dcm: q = q_yaw * q_pitch * q_roll."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy])


def q_to_euler(q):
    """Z-Y-X Euler angles (roll, pitch, yaw) from a quaternion."""
    w, x, y, z = q_normalize(q)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - x * z), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def q_derivative(q, omega_body):
    """dq/dt = 0.5 * q * [0, omega] for body rates omega (rad/s)."""
    return 0.5 * q_mul(q, np.concatenate([[0.0], omega_body]))


def q_integrate(q, omega_body, dt):
    """One step of attitude propagation with a constant body rate.

    Exact for constant omega: turn by |omega| dt about omega's direction.
    This is what autopilots do with each gyro "delta angle".
    """
    angle = np.linalg.norm(omega_body) * dt
    if angle < 1e-12:
        return q_normalize(q)
    dq = q_from_axis_angle(omega_body, angle)
    return q_normalize(q_mul(q, dq))


def q_slerp(q0, q1, t):
    """Spherical linear interpolation, t from 0 to 1, along the short way."""
    q0, q1 = q_normalize(q0), q_normalize(q1)
    d = np.dot(q0, q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:                                   # nearly equal: lerp
        return q_normalize(q0 + t * (q1 - q0))
    th = np.arccos(d)
    return (np.sin((1 - t) * th) * q0 + np.sin(t * th) * q1) / np.sin(th)


def attitude_error(q, q_des):
    """PX4-style attitude error (mc_att_control/AttitudeControl.cpp).

    qe = q^-1 * q_des is the turn from the present to the wanted attitude,
    in body axes; 2 * imag(qe) ~ rotation vector (rad) for small errors.
    """
    qe = q_canonical(q_mul(q_conj(q), q_des))
    return 2.0 * qe[1:]


# ------------------------------------------------------------------ frames
def ned_to_enu(v):
    """NED (PX4/ArduPilot) to ENU (ROS): swap x and y, flip z."""
    n, e, d = v
    return np.array([e, n, -d])


enu_to_ned = ned_to_enu          # the same swap works both ways


def frd_to_flu(v):
    """Body FRD (PX4/ArduPilot) to body FLU (ROS): flip y and z."""
    f, r, d = v
    return np.array([f, -r, -d])


flu_to_frd = frd_to_flu


if __name__ == "__main__":
    deg = np.radians
    R = euler_to_dcm(deg(10), deg(20), deg(30))
    q = euler_to_q(deg(10), deg(20), deg(30))
    np.set_printoptions(precision=4, suppress=True)
    print("R =\n", R)
    print("q =", q, " |q| =", np.linalg.norm(q))
    print("R from q matches:", np.allclose(R, q_to_dcm(q)))
    print("Euler back (deg):", np.degrees(q_to_euler(q)))
