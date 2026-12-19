"""Optimisation: find the compass offset by walking downhill (Chapter 4, 4.9).

  python3 gradient_descent.py

The drone is turned slowly on a flat table (yaw only), so its magnetometer's
x-y readings trace a circle of radius h (the horizontal field) whose centre
is the hard-iron offset (bx, by).  We look for the centre that makes the cost
    J(b) = mean( (|m_i - b| - h)^2 )
smallest, three ways:
  * gradient descent with three step sizes (the last one too big),
  * Gauss-Newton (uses the shape of the residuals, converges in a few steps),
  * Levenberg-Marquardt from SciPy (what ArduPilot's calibrator uses).
"""
import numpy as np
from scipy.optimize import least_squares

H_MG = 397.8                      # horizontal field at Hyderabad (mGauss)
TRUE_B = np.array([85.0, -140.0])
NOISE_MG = 4.0


def readings(n=60, seed=11):
    rng = np.random.default_rng(seed)
    yaw = np.sort(rng.uniform(0, 2 * np.pi, n))
    m = TRUE_B + H_MG * np.column_stack([np.cos(yaw), -np.sin(yaw)])
    return m + rng.normal(0, NOISE_MG, m.shape)


def residuals(b, m):
    return np.linalg.norm(m - b, axis=1) - H_MG


def cost(b, m):
    return np.mean(residuals(b, m) ** 2)


def gradient(b, m):
    d = m - b
    dist = np.linalg.norm(d, axis=1)
    r = dist - H_MG
    # d r_i / d b = -(m_i - b) / |m_i - b|
    return np.mean(2 * r[:, None] * (-d / dist[:, None]), axis=0)


def gradient_descent(m, b0, alpha, iters=60):
    b, path = np.array(b0, float), [np.array(b0, float)]
    for _ in range(iters):
        b = b - alpha * gradient(b, m)
        path.append(b.copy())
        if not np.all(np.isfinite(b)) or np.linalg.norm(b) > 1e4:
            break
    return np.array(path)


def gauss_newton(m, b0, iters=8):
    b, path = np.array(b0, float), [np.array(b0, float)]
    for _ in range(iters):
        d = m - b
        dist = np.linalg.norm(d, axis=1)
        r = dist - H_MG
        Jm = -d / dist[:, None]                  # Jacobian, n x 2
        step = np.linalg.solve(Jm.T @ Jm, -Jm.T @ r)
        b = b + step
        path.append(b.copy())
    return np.array(path)


def main():
    m = readings()
    b0 = np.array([0.0, 0.0])                    # start: "no offset"
    print(f"start  b = {b0}, cost {cost(b0, m):9.1f} mGauss^2")
    best = least_squares(residuals, b0, args=(m,), method="lm").x
    for alpha in (0.1, 0.9, 2.1):
        p = gradient_descent(m, b0, alpha)
        dist = np.linalg.norm(p - best, axis=1)
        n = next((i for i, d in enumerate(dist) if d < 0.1), None)
        status = (f"within 0.1 mGauss of the answer after {n} steps" if n
                  else f"after {len(p) - 1} steps b = {np.round(p[-1], 1)},"
                       f" still {dist[-1]:.1f} mGauss away, "
                       f"cost {cost(p[-1], m):.3g}")
        print(f"gradient descent, step {alpha:3.1f}: {status}")
    p = gauss_newton(m, b0)
    for i, b in enumerate(p[:5]):
        print(f"Gauss-Newton step {i}: b = {np.round(b, 2)}, "
              f"cost {cost(b, m):9.2f}")
    sol = least_squares(residuals, b0, args=(m,), method="lm")
    print(f"Levenberg-Marquardt (SciPy): b = {np.round(sol.x, 2)}, "
          f"{sol.nfev} cost evaluations")
    print(f"true offset {TRUE_B}")


if __name__ == "__main__":
    main()
