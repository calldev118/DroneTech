"""Tests for rotlib.  Run:  python3 test_rotlib.py   (or: pytest test_rotlib.py)

Every function is checked two ways: against SciPy's independent Rotation
class, and against properties every rotation must have.
"""
import numpy as np
from scipy.spatial.transform import Rotation

import rotlib as rl

rng = np.random.default_rng(4)
N = 2000


def random_euler():
    return (rng.uniform(-np.pi, np.pi), rng.uniform(-1.5, 1.5),
            rng.uniform(-np.pi, np.pi))


def test_dcm_matches_scipy():
    for _ in range(N):
        r, p, y = random_euler()
        R = rl.euler_to_dcm(r, p, y)
        # SciPy: capital letters = intrinsic axes, applied z, then y, then x
        R_sp = Rotation.from_euler("ZYX", [y, p, r]).as_matrix()
        assert np.allclose(R, R_sp, atol=1e-12)
        assert rl.is_rotation(R)


def test_quaternion_matches_scipy():
    for _ in range(N):
        r, p, y = random_euler()
        q = rl.euler_to_q(r, p, y)
        x, yy, z, w = Rotation.from_euler("ZYX", [y, p, r]).as_quat()
        assert np.allclose(rl.q_canonical(q), rl.q_canonical([w, x, yy, z]))
        assert np.allclose(rl.q_to_dcm(q), rl.euler_to_dcm(r, p, y))


def test_round_trips():
    for _ in range(N):
        e = random_euler()
        q = rl.euler_to_q(*e)
        assert np.allclose(rl.q_to_euler(q), e, atol=1e-9)
        assert np.allclose(rl.dcm_to_euler(rl.euler_to_dcm(*e)), e, atol=1e-9)
        assert np.allclose(rl.dcm_to_q(rl.q_to_dcm(q)), rl.q_canonical(q))


def test_rotate_vector_three_ways():
    for _ in range(200):
        e = random_euler()
        v = rng.normal(size=3)
        q = rl.euler_to_q(*e)
        a = rl.euler_to_dcm(*e) @ v
        b = rl.q_rotate(q, v)
        axis, ang = rl.q_to_axis_angle(q)
        c = rl.axis_angle_to_dcm(axis, ang) @ v
        assert np.allclose(a, b) and np.allclose(a, c)


def test_composition_order():
    # rotating about body axes: R_total = R_first @ R_second
    qa = rl.q_from_axis_angle([0, 0, 1], 0.7)
    qb = rl.q_from_axis_angle([1, 0, 0], -0.4)
    assert np.allclose(rl.q_to_dcm(rl.q_mul(qa, qb)),
                       rl.q_to_dcm(qa) @ rl.q_to_dcm(qb))
    assert not np.allclose(rl.q_mul(qa, qb), rl.q_mul(qb, qa))


def test_gimbal_lock():
    # at pitch +90 deg only (yaw - roll) matters
    R1 = rl.euler_to_dcm(np.radians(30), np.pi / 2, np.radians(50))
    R2 = rl.euler_to_dcm(np.radians(0), np.pi / 2, np.radians(20))
    assert np.allclose(R1, R2)
    r, p, y = rl.dcm_to_euler(R1)
    assert np.isclose(r, 0) and np.isclose(np.degrees(y), 20)


def test_integration_constant_rate():
    q = np.array([1.0, 0, 0, 0])
    w = np.radians([0, 0, 90])            # 90 deg/s yaw for 1 s
    for _ in range(400):
        q = rl.q_integrate(q, w, 1 / 400)
    assert np.isclose(np.degrees(rl.q_to_euler(q)[2]), 90)


def test_slerp_and_error():
    q0 = rl.euler_to_q(0, 0, 0)
    q1 = rl.euler_to_q(0, 0, np.radians(80))
    half = rl.q_slerp(q0, q1, 0.5)
    assert np.isclose(np.degrees(rl.q_to_euler(half)[2]), 40)
    e = rl.attitude_error(rl.euler_to_q(np.radians(5), 0, 0), q0)
    assert np.allclose(np.degrees(e), [-5, 0, 0], atol=0.01)


def test_frames():
    v = np.array([3.0, 4.0, -2.0])                      # N, E, D
    assert np.allclose(rl.ned_to_enu(v), [4, 3, 2])
    assert np.allclose(rl.enu_to_ned(rl.ned_to_enu(v)), v)
    assert np.allclose(rl.flu_to_frd(rl.frd_to_flu(v)), v)


if __name__ == "__main__":
    tests = [f for n, f in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print(f"ok   {t.__name__}")
    print(f"{len(tests)} tests passed")
