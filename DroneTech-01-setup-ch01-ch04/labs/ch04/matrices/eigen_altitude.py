"""Eigenvalues decide how a controlled drone behaves (Chapter 4, 4.2 and 4.4).

  python3 eigen_altitude.py

An altitude controller with gains kp and kd pushes the height error e like a
spring and a damper:  e'' = -kp e - kd e'.  As a state equation x' = A x with
x = [e, e'], A = [[0, 1], [-kp, -kd]].  The eigenvalues of A are the poles of
the transfer function; they say whether the error dies away, rings or grows.
"""
import numpy as np
from scipy.linalg import expm

CASES = [("kp 4, kd 1", 4.0, 1.0), ("kp 4, kd 4", 4.0, 4.0),
         ("kp 4, kd 2.8", 4.0, 2.8), ("kp 4, kd -0.5 (wrong sign)", 4.0, -0.5)]


def response(A, x0, t):
    """Exact solution x(t) = expm(A t) x0."""
    return np.array([expm(A * ti) @ x0 for ti in t])


def main():
    t = np.linspace(0, 10, 501)
    for name, kp, kd in CASES:
        A = np.array([[0, 1], [-kp, -kd]])
        lam = np.linalg.eigvals(A)
        wn = np.sqrt(kp)
        zeta = kd / (2 * wn)
        x = response(A, np.array([1.0, 0.0]), t)       # 1 m error, at rest
        print(f"{name:28s} eigenvalues {np.round(lam, 3)}  "
              f"zeta {zeta:5.2f}  error after 5 s {x[250, 0]: .3f} m")


if __name__ == "__main__":
    main()
