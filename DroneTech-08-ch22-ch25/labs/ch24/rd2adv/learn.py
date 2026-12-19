"""Section 24.8: learning the part of the dynamics the model leaves out.

From any flight log the 'residual' force is what the accelerometer feels minus what the
rotors push, the thrust coming from rpm telemetry (k_t w^2):
    d = R (m a_body - [0, 0, -sum k_t w_i^2])          (NED, newtons)
In still air this is the drag. Two learners fit d against the velocity:
  PhysDrag   least squares on physics-shaped features: v and |v| v (rotor drag and body
             drag), horizontal and vertical separately: 4 numbers
  MLP        a small neural network, 3 inputs -> 2 x 32 tanh -> 3 outputs (about 1,300
             weights), trained with Adam: knows nothing about physics
Both expose force(v), so either can replace the drag model in the flatness feed-forward.
"""
import numpy as np

from . import plant as PL


def residual_force(log, every=4):
    """(velocities, residual forces) from a simulator log, NED."""
    t = log["t"][::every]
    v = log["v"][::every]
    q = log["q"][::every]
    acc_b = log["acc"][::every]                   # specific force, body (the accelerometer)
    om = log["om"][::every]
    d = []
    for qi, ab, wi in zip(q, acc_b, om):
        R = PL.dcm(qi)
        thrust_b = np.array([0.0, 0.0, -(PL.RD.K_T * wi * wi).sum()])
        d.append(R @ (PL.MASS * ab - thrust_b))
    return t, v, np.array(d)


class PhysDrag:
    def fit(self, v, d):
        vh, vz = v[:, :2], v[:, 2]
        sp = np.linalg.norm(v, axis=1)
        Xh = np.column_stack([vh.ravel(), (sp[:, None] * vh).ravel()])
        self.ch = np.linalg.lstsq(Xh, d[:, :2].ravel(), rcond=None)[0]
        Xz = np.column_stack([vz, sp * vz])
        self.cz = np.linalg.lstsq(Xz, d[:, 2], rcond=None)[0]
        return self

    def force(self, v):
        v = np.asarray(v, float)
        sp = np.linalg.norm(v)
        return np.array([self.ch[0] * v[0] + self.ch[1] * sp * v[0],
                         self.ch[0] * v[1] + self.ch[1] * sp * v[1],
                         self.cz[0] * v[2] + self.cz[1] * sp * v[2]])

    def describe(self):
        """The fitted numbers in Chapter 20's terms: mu (1/s) and C_D A (m^2)."""
        rho = PL.RD.RHO
        return dict(mu=float(-self.ch[0] / PL.MASS), cda_xy=float(-2 * self.ch[1] / rho),
                    lin_z=float(-self.cz[0]), cda_z=float(-2 * self.cz[1] / rho))


class MLP:
    def __init__(self, hidden=32, seed=0):
        rng = np.random.default_rng(seed)
        sizes = [3, hidden, hidden, 3]
        self.W = [rng.standard_normal((a, b)) * np.sqrt(1.0 / a) for a, b in zip(sizes[:-1], sizes[1:])]
        self.b = [np.zeros(b) for b in sizes[1:]]

    def n_weights(self):
        return int(sum(w.size for w in self.W) + sum(b.size for b in self.b))

    def _fwd(self, X):
        hs = [X]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            z = hs[-1] @ W + b
            hs.append(np.tanh(z) if i < len(self.W) - 1 else z)
        return hs

    def fit(self, v, d, epochs=3000, lr=3e-3, seed=0):
        self.vs = np.abs(v).max() + 1e-9           # scale inputs and outputs to about 1
        self.ds = np.abs(d).max() + 1e-9
        X, Y = v / self.vs, d / self.ds
        params = self.W + self.b
        m = [np.zeros_like(p) for p in params]
        s = [np.zeros_like(p) for p in params]
        nW = len(self.W)
        for k in range(1, epochs + 1):
            hs = self._fwd(X)
            g = 2 * (hs[-1] - Y) / len(X)
            grads_W, grads_b = [None] * nW, [None] * nW
            for i in range(nW - 1, -1, -1):
                grads_W[i] = hs[i].T @ g
                grads_b[i] = g.sum(0)
                if i:
                    g = (g @ self.W[i].T) * (1 - hs[i] ** 2)
            grads = grads_W + grads_b
            for j, (p, gr) in enumerate(zip(params, grads)):     # Adam
                m[j] = 0.9 * m[j] + 0.1 * gr
                s[j] = 0.999 * s[j] + 0.001 * gr * gr
                p -= lr * (m[j] / (1 - 0.9 ** k)) / (np.sqrt(s[j] / (1 - 0.999 ** k)) + 1e-8)
        self.loss = float(np.mean((self._fwd(X)[-1] - Y) ** 2))
        return self

    def force(self, v):
        return self._fwd(np.asarray(v, float)[None, :] / self.vs)[-1][0] * self.ds
