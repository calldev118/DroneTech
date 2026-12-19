"""Lab 33.1: learning from examples, in plain NumPy.

Task: is there a hot cell near the centre of this 16 x 16 thermal patch? Patches
come from Lab 33.3's pictures. Yes: every labelled hot cell, shifted by up to
4 px. No, three times as many: a third at random places, two thirds near the
warmest point of a random 64 x 64 window, shifted the same way (substrings,
dust, glare, inverters, warm cells: the "hard negatives"), all at least 10 px
from any hot cell. (Centring the hard negatives exactly while shifting the hot
cells taught the neuron a shortcut: "bright in the very middle means no".)
    1. One neuron (logistic regression) trained by gradient descent; its 256
       weights, drawn as a picture, show what it learned to look for.
    2. A network with one hidden layer of 32 neurons, trained by back-
       propagation with mini-batches, at four learning rates.
    3. A gradient check: back-propagation against finite differences.
    4. Overfitting: the same network trained on 40 patches and on all of them.

Run:  tools/ml/venv/bin/python labs/ch33/learn_lab.py      (about 1 minute)
Out:  results/learn.json, results/learn_curves.npz
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset_lab as ds  # noqa: E402

OUT = HERE / "results"
P = 16                                                 # patch size, px


def patches(split, rng, neg_per_pos=3):
    imgs, meta = ds.load(split)
    X, y = [], []
    for img, m in zip(imgs, meta):
        hot = [((lb["box"][0] + lb["box"][2]) / 2, (lb["box"][1] + lb["box"][3]) / 2)
               for lb in m["labels"] if lb["cls"] == 0 and lb["vis"] >= 0.5]
        for cx, cy in hot:
            jx, jy = rng.integers(-4, 5, 2)
            x, yy = int(round(cx)) - P // 2 + jx, int(round(cy)) - P // 2 + jy
            if 0 <= x <= img.shape[1] - P and 0 <= yy <= img.shape[0] - P:
                X.append(img[yy:yy + P, x:x + P])
                y.append(1)
        n, tries = 0, 0
        while n < neg_per_pos * max(len(hot), 1) and tries < 500:
            tries += 1
            if n % 3 == 0:                             # a random place
                cx = int(rng.integers(P // 2, img.shape[1] - P // 2))
                cy = int(rng.integers(P // 2, img.shape[0] - P // 2))
            else:                                      # the warmest point nearby
                x0 = int(rng.integers(0, img.shape[1] - 64))
                y0 = int(rng.integers(0, img.shape[0] - 64))
                win = np.asarray(img[y0:y0 + 64, x0:x0 + 64])
                j, i = np.unravel_index(int(np.argmax(win)), win.shape)
                jx, jy = rng.integers(-4, 5, 2)        # shifted like the hot cells
                cx = int(np.clip(x0 + i + jx, P // 2, img.shape[1] - P // 2))
                cy = int(np.clip(y0 + j + jy, P // 2, img.shape[0] - P // 2))
            if all(np.hypot(cx - hx, cy - hy) > 10 for hx, hy in hot):
                X.append(img[cy - P // 2:cy + P // 2, cx - P // 2:cx + P // 2])
                y.append(0)
                n += 1
    X = np.array(X, np.float32).reshape(len(X), -1) / 255
    return X, np.array(y, np.float32)


def sigmoid(z):
    return 1 / (1 + np.exp(-np.clip(z, -30, 30)))


def bce(p, y):
    p = np.clip(p, 1e-7, 1 - 1e-7)
    return float(-np.mean(y * np.log(p) + (1 - y) * np.log(1 - p)))


def neuron(Xt, yt, Xv, yv, lr, steps=3000):
    """Logistic regression by full-batch gradient descent."""
    w, b = np.zeros(Xt.shape[1]), 0.0
    curve = []
    for s in range(steps):
        p = sigmoid(Xt @ w + b)
        g = p - yt                                     # dLoss/dz for each patch
        w -= lr * Xt.T @ g / len(yt)
        b -= lr * g.mean()
        if s % 25 == 0 or s == steps - 1:
            pv = sigmoid(Xv @ w + b)
            curve.append((s, bce(p, yt), bce(pv, yv), float(((pv > 0.5) == yv).mean())))
    return w, b, np.array(curve)


class MLP:
    """256 inputs -> `hidden` ReLU neurons -> 1 sigmoid output."""

    def __init__(self, n_in, hidden, rng):
        self.W1 = rng.normal(0, np.sqrt(2 / n_in), (n_in, hidden))   # He start
        self.b1 = np.zeros(hidden)
        self.W2 = rng.normal(0, np.sqrt(1 / hidden), (hidden, 1))
        self.b2 = np.zeros(1)

    def forward(self, X):
        self.X = X
        self.z1 = X @ self.W1 + self.b1
        self.a1 = np.maximum(self.z1, 0)
        return sigmoid(self.a1 @ self.W2 + self.b2)[:, 0]

    def backward(self, p, y):
        """Gradients of the mean cross-entropy (the chain rule, layer by layer)."""
        n = len(y)
        dz2 = (p - y)[:, None] / n                     # (n, 1)
        gW2 = self.a1.T @ dz2
        gb2 = dz2.sum(0)
        dz1 = (dz2 @ self.W2.T) * (self.z1 > 0)        # through the ReLU
        gW1 = self.X.T @ dz1
        gb1 = dz1.sum(0)
        return gW1, gb1, gW2, gb2

    def params(self):
        return [self.W1, self.b1, self.W2, self.b2]


def train_mlp(Xt, yt, Xv, yv, hidden=32, lr=0.1, epochs=60, bs=64, seed=0, wd=0.0):
    rng = np.random.default_rng(seed)
    net = MLP(Xt.shape[1], hidden, rng)
    curve = []
    for ep in range(epochs):
        order = rng.permutation(len(yt))
        for i in range(0, len(yt), bs):
            k = order[i:i + bs]
            p = net.forward(Xt[k])
            for prm, g in zip(net.params(), net.backward(p, yt[k])):
                prm -= lr * (g + wd * prm)
        pt, pv = net.forward(Xt), net.forward(Xv)
        curve.append((ep + 1, bce(pt, yt), bce(pv, yv), float(((pt > 0.5) == yt).mean()),
                      float(((pv > 0.5) == yv).mean())))
    return net, np.array(curve)


def grad_check(Xt, yt, rng):
    net = MLP(Xt.shape[1], 8, rng)
    X, y = Xt[:20], yt[:20]
    grads = net.backward(net.forward(X), y)
    worst = 0.0
    for prm, g in zip(net.params(), grads):
        for _ in range(5):
            i = tuple(int(rng.integers(s)) for s in prm.shape)
            old = prm[i]
            prm[i] = old + 1e-5
            lp = bce(net.forward(X), y)
            prm[i] = old - 1e-5
            lm = bce(net.forward(X), y)
            prm[i] = old
            num = (lp - lm) / 2e-5
            worst = max(worst, abs(num - g[i]) / max(abs(num) + abs(g[i]), 1e-12))
    return worst


def pr(p, y, t=0.5):
    tp = float(((p > t) & (y == 1)).sum())
    return dict(precision=round(tp / max(float((p > t).sum()), 1), 3),
                recall=round(tp / max(float(y.sum()), 1), 3))


def main():
    rng = np.random.default_rng(0)
    Xt, yt = patches("train", rng)
    Xv, yv = patches("val", rng)
    mu, sd = Xt.mean(), Xt.std()
    Xt, Xv = (Xt - mu) / sd, (Xv - mu) / sd
    res = dict(train=[len(yt), int(yt.sum())], val=[len(yv), int(yv.sum())])
    # Gradient descent is stable only for steps below 2 / lambda_max, where
    # lambda_max is the largest eigenvalue of the inputs' correlation matrix
    # (the same bound as the LMS adaptive filter's).
    lam = float(np.linalg.eigvalsh(Xt.T @ Xt / len(Xt))[-1])
    res["lambda_max"] = round(lam, 1)
    w, b, c_bad = neuron(Xt, yt, Xv, yv, lr=0.5, steps=400)
    res["neuron_lr0.5"] = dict(val_acc=round(c_bad[-1, 3], 4),
                               train_loss_max=round(float(c_bad[:, 1].max()), 3))
    w, b, c_neuron = neuron(Xt, yt, Xv, yv, lr=1 / lam)
    pv = sigmoid(Xv @ w + b)
    res["neuron"] = dict(lr=round(1 / lam, 5), val_acc=round(c_neuron[-1, 3], 4),
                         val_loss=round(c_neuron[-1, 2], 4),
                         train_loss=round(c_neuron[-1, 1], 4), **pr(pv, yv))
    res["always_no_acc"] = round(1 - float(yv.mean()), 4)
    curves = dict(neuron=c_neuron, neuron_bad=c_bad, weights=w.reshape(P, P))
    res["lr"] = {}
    for lr in (0.003, 0.03, 0.3, 3.0):
        net, c = train_mlp(Xt, yt, Xv, yv, lr=lr, epochs=40)
        curves[f"lr{lr}"] = c
        res["lr"][str(lr)] = dict(final_train_loss=round(c[-1, 1], 4),
                                  final_val_loss=round(c[-1, 2], 4),
                                  val_acc=round(c[-1, 4], 4))
        if lr == 0.3:
            res["mlp"] = dict(val_acc=round(c[-1, 4], 4), **pr(net.forward(Xv), yv))
    res["grad_check_worst_rel_error"] = float(f"{grad_check(Xt, yt, rng):.2e}")
    small = rng.choice(len(yt), 40, replace=False)
    net, c_small = train_mlp(Xt[small], yt[small], Xv, yv, hidden=32, lr=0.3,
                             epochs=300, bs=40)
    curves["small"] = c_small
    best = int(np.argmin(c_small[:, 2]))
    res["small"] = dict(n=40, final_train_acc=round(c_small[-1, 3], 4),
                        final_val_acc=round(c_small[-1, 4], 4),
                        final_train_loss=round(c_small[-1, 1], 4),
                        final_val_loss=round(c_small[-1, 2], 4),
                        best_val_loss=round(c_small[best, 2], 4), best_epoch=best + 1)
    i_pos = np.nonzero(yv == 1)[0][:6]
    i_neg = np.nonzero(yv == 0)[0][:6]
    curves["examples"] = (np.concatenate([Xv[i_pos], Xv[i_neg]]) * sd + mu).reshape(-1, P, P)
    OUT.mkdir(exist_ok=True)
    (OUT / "learn.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "learn_curves.npz", **curves)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
