"""Run the model: a fixed-step integrator, a controller called at its own rate (zero-order hold
between calls, like real firmware) and a logger (book Section 20.7)."""
import csv
from pathlib import Path

import numpy as np

from . import model as MD
from rotlib import q_to_euler  # noqa: E402


class Sim:
    def __init__(self, P=None, x0=None, dt=0.001, wind=None, integrator="rk4", ground=True):
        self.P = P or MD.Params()
        self.x = MD.state0([0, 0, -10.0], self.P.n) if x0 is None else np.array(x0, float)
        self.dt, self.t = dt, 0.0
        self.wind = wind or (lambda t: np.zeros(3))
        self.step_fn = MD.rk4 if integrator == "rk4" else MD.euler
        self.ground = ground

    def run(self, t_end, controller=None, setpoint=None, u_fixed=None, events=None, log_every=1):
        """Fly until t_end. setpoint(t) -> dict for the controller; u_fixed(t) -> duties
        (open loop); events: list of (time, function(sim)) e.g. a motor failure."""
        n_ctrl = 1 if controller is None else max(1, int(round(controller.dt / self.dt)))
        u = np.full(self.P.n, MD.RD.U_HOVER)
        events = sorted(events or [], key=lambda e: e[0])
        rows = []
        k = 0
        while self.t < t_end - 1e-12:
            while events and events[0][0] <= self.t + 1e-12:
                events.pop(0)[1](self)
            w_air = self.wind(self.t)
            if k % n_ctrl == 0:
                if controller is not None:
                    u = controller(self.t, self.x, setpoint(self.t))
                elif u_fixed is not None:
                    u = u_fixed(self.t)
                u = np.clip(u, 0.0, 1.0)
            if k % log_every == 0:
                rows.append(self._row(u, w_air, controller))
            self.x = self.step_fn(self.P, self.x, u, w_air, self.dt)
            if self.ground and self.x[2] > 0.0:           # simple ground: no sinking in
                self.x[2] = 0.0
                self.x[3:6] = np.where(self.x[3:6] > 0, 0.0, self.x[3:6]) * [0, 0, 1]
                self.x[10:13] = 0.0
            self.t += self.dt
            k += 1
        rows.append(self._row(u, self.wind(self.t), controller))
        return self._pack(rows)

    def _row(self, u, w_air, ctrl):
        f = MD.forces(self.P, self.x, u, w_air)
        acc = f["F"] / self.P.mass
        cmd = ctrl.log.get("cmd", np.full(4, np.nan)) if ctrl is not None else np.full(4, np.nan)
        return np.concatenate([[self.t], self.x, u, f["thrust"], f["i"], [f["v_bus"]], w_air, acc,
                               q_to_euler(self.x[6:10]), cmd])

    def _pack(self, rows):
        a = np.array(rows)
        n = self.P.n
        cols = {"t": 1, "p": 3, "v": 3, "q": 4, "w": 3, "om": n, "u": n, "thrust": n, "i": n,
                "v_bus": 1, "wind": 3, "acc": 3, "euler": 3, "cmd": 4}
        out, j = {}, 0
        for name, w in cols.items():
            out[name] = a[:, j] if w == 1 else a[:, j:j + w]
            j += w
        out["i_batt"] = np.sum(out["u"] * out["i"], axis=1)
        return out


def save_csv(log, path, every=10):
    """Write a log to CSV (every n-th row), columns named like t, p0, p1, ..."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    names, cols = [], []
    for k, v in log.items():
        if v.ndim == 1:
            names.append(k)
            cols.append(v)
        else:
            for j in range(v.shape[1]):
                names.append(f"{k}{j}")
                cols.append(v[:, j])
    data = np.column_stack(cols)[::every]
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(names)
        for r in data:
            w.writerow([f"{x:.6g}" for x in r])


def load_csv(path):
    with Path(path).open() as f:
        r = csv.reader(f)
        names = next(r)
        data = np.array([[float(x) for x in row] for row in r])
    out = {}
    for j, n in enumerate(names):
        out[n] = data[:, j]
    return out
