"""Lab 24.1 (Sections 24.1 and 24.2): PID vs LQR vs MPC on the same windy trajectory.

All three fly RD-2 (Chapter 20's model) through Chapter 23's ArduPilot attitude and rate
loops; only the position controller differs (rd2adv/outer.py):
  pid  ArduPilot's AC_PosControl fed position, velocity and acceleration targets
  lqr  per-axis LQR with integral action on the identified attitude-loop model
  mpc  1 s preview, 30 deg lean limit as constraints, disturbance estimate

  ident     steps of commanded acceleration -> fitted model of the inner loops (two lags)
  compare   figure-eight 20 m x 10 m: calm (14 s lap), 8 m/s gusty wind, at the lean limit (12 s)
  horizon   MPC with 0.25 / 0.5 / 1 / 2 s of look-ahead on the fast lap
  weights   LQR position weight against effort (Bryson's rule and the cab app)

Run:  python labs/ch24/compare/compare_lab.py [ident|compare|horizon|weights]   (about 25 min)
"""
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import acl                                        # noqa: E402
from rd2adv import outer as O, traj as TR          # noqa: E402

PRM = acl.fcl.params(**acl.fcl.RD2_RATE)
# what the position loops see: truth + coloured noise the size of Chapter 22's estimator
# errors: position 5 cm (1 s correlation), velocity 5 cm/s (0.1 s); ASSUMED values
NOISE = (0.05, 1.0, 0.05, 0.1)
SCEN = {"calm": (14.0, 0.0), "wind8": (14.0, 8.0), "fast": (12.0, 0.0)}


def quiet(fn):
    """qpOASES prints a banner when it starts: send C-level stdout to /dev/null for it."""
    sys.stdout.flush()
    fd = os.dup(1)
    with open(os.devnull, "w") as dn:
        os.dup2(dn.fileno(), 1)
        try:
            return fn()
        finally:
            sys.stdout.flush()
            os.dup2(fd, 1)
            os.close(fd)


def models():
    j = acl.load("ident")
    return tuple(j["horizontal"]["fit"]), tuple(j["vertical"]["fit"])


def make(name, tr, **kw):
    mh, mv = models()
    if name == "pid":
        return None
    if name == "lqr":
        return O.LQROuter(mh, mv, **kw)
    return quiet(lambda: O.MPCOuter(mh, mv, traj=tr, **kw))


def run(name, period, wspd, seed=3, **kw):
    tr = TR.FigureEight(a=10.0, period=period, h=10.0, ramp=4.0, t0=1.0)
    t_end = 1 + 4 + 2 * period
    outer = make(name, tr, **kw)
    fc = O.AdvFC(outer=outer, prm=PRM, sim_dt=acl.DT, est_noise=NOISE)
    wind = acl.wind(wspd, seed=seed, t_end=t_end + 1) if wspd else None
    log, per_call = acl.fly(fc, t_end, O.track_setpoint(tr), wind_fn=wind)
    m = acl.track_metrics(log, tr, t0=5.0)
    k = log["t"] >= 5.0
    m["rate_rms"] = float(np.degrees(np.sqrt(np.mean(log["w"][k, :2] ** 2))))
    du = np.diff(log["u"][k], axis=0) / np.diff(log["t"][k])[:, None]
    m["duty_rate_rms"] = float(np.sqrt(np.mean(du ** 2)))
    m["fc_us_per_call"] = per_call * 1e6
    if isinstance(outer, O.MPCOuter):
        m["solve_ms"] = outer.solve_time / outer.n_solves * 1e3
        m["active_pct"] = 100.0 * outer.n_active / outer.n_solves
    ref = np.array([tr(t)[0] for t in log["t"]])
    return m, log, ref, outer


def ident():
    out = {}
    for key, ax, amp in (("horizontal", 0, 1.0), ("vertical", 2, -1.0), ("vertical_down", 2, 1.0)):
        fc = O.AdvFC(outer=O.StepOuter(ax, amp), prm=PRM, sim_dt=acl.DT)
        log, _ = acl.fly(fc, 3.5, O.track_setpoint(TR.Hover()))
        fit, rmse = O.fit_axis(log["t"], log["v"][:, ax], amp)
        out[key] = dict(fit=fit, rmse=rmse, amp=amp)
        print(f"{key:14s} tau1 {fit[0]:.3f} s  tau2 {fit[1]:.3f} s  b {fit[2]:.2f} 1/s"
              f"  (rms misfit {rmse * 100:.1f} cm/s)")
    acl.save("ident", out)


def compare():
    res, arrays = {}, {}
    for sc, (period, wspd) in SCEN.items():
        for name in ("pid", "lqr", "mpc"):
            m, log, ref, outer = run(name, period, wspd)
            res[f"{sc}_{name}"] = m
            print(f"{sc:6s} {name}: rms {m['rms'] * 100:5.1f} cm (horizontal {m['rms_h'] * 100:5.1f},"
                  f" vertical {m['rms_z'] * 100:4.1f}), max {m['max'] * 100:5.1f} cm,"
                  f" lean max {m['tilt_max']:4.1f} deg, duty rate {m['duty_rate_rms']:.2f} /s",
                  m.get("solve_ms", ""))
            k = f"{sc}_{name}"
            arrays[k + "_t"], arrays[k + "_p"] = log["t"][::4], log["p"][::4]
            arrays[k + "_q"], arrays[k + "_u"] = log["q"][::4], log["u"][::4]
            arrays[k + "_ref"] = ref[::4]
    acl.save("compare", res, **arrays)


def horizon():
    res, arrays = {}, {}
    period = SCEN["fast"][0]
    for N in (5, 10, 20, 40):
        m, log, ref, outer = run("mpc", period, 0.0, N=N)
        res[f"N{N}"] = m
        print(f"horizon {N * 0.05:4.2f} s: rms {m['rms'] * 100:5.1f} cm, max {m['max'] * 100:5.1f} cm,"
              f" QP {m['solve_ms']:.2f} ms, constraint active {m['active_pct']:.0f} % of plans")
    # one plan, captured as the drone enters a turn, for the figure
    tr = TR.FigureEight(a=10.0, period=period, h=10.0, ramp=4.0, t0=1.0)
    mh, mv = models()
    outer = quiet(lambda: O.MPCOuter(mh, mv, traj=tr, N=20))
    plans = []
    orig = outer.plan

    def plan(t, pos, vel):
        u = orig(t, pos, vel)
        if abs(t - 12.5) < 0.026 or abs(t - 10.0) < 0.026:
            tt, U, refs, d = outer.last_plan
            plans.append((tt, pos.copy(), vel.copy(), U.copy(),
                          np.array([r[0] for r in refs]), predict(outer, pos, vel, U)))
        return u
    outer.plan = plan
    fc = O.AdvFC(outer=outer, prm=PRM, sim_dt=acl.DT, est_noise=NOISE)
    log, _ = acl.fly(fc, 16.0, O.track_setpoint(tr))
    for i, (tt, pos, vel, U, refs, pred) in enumerate(plans):
        arrays[f"plan{i}_t"], arrays[f"plan{i}_pos"] = np.array(tt), pos
        arrays[f"plan{i}_U"], arrays[f"plan{i}_ref"], arrays[f"plan{i}_pred"] = U, refs, pred
    arrays["fly_t"], arrays["fly_p"] = log["t"][::4], log["p"][::4]
    arrays["fly_ref"] = np.array([tr(t)[0] for t in log["t"][::4]])
    acl.save("horizon", res, **arrays)


def predict(mpc, pos, vel, U):
    """The positions the MPC expects for its planned inputs U (3 x N)."""
    out = []
    for ax in range(3):
        x0 = np.array([pos[ax], vel[ax], mpc.lag[ax, 0], mpc.lag[ax, 1]])
        X = mpc.Phi[ax] @ x0 + mpc.Gam[ax] @ U[ax] + mpc.Dd[ax] * mpc.d_hat[ax]
        out.append(X[0::2])
    return np.array(out).T


def weights():
    res = {}
    for qp in (1.0, 4.0, 16.0, 64.0, 256.0):
        q = (qp / 4, qp, 4.0, 0.2, 0.05)
        m, log, ref, outer = run("lqr", SCEN["wind8"][0], SCEN["wind8"][1], q=q)
        m["K_h"] = outer.K[0].tolist()
        res[f"q{qp:g}"] = m
        print(f"LQR position weight {qp:5g}: K_p {outer.K[0][1]:5.2f}, rms {m['rms_h'] * 100:5.1f} cm,"
              f" body rate {m['rate_rms']:.1f} deg/s rms, motor duty rate {m['duty_rate_rms']:.2f} /s")
    acl.save("weights", res)


if __name__ == "__main__":
    parts = sys.argv[1:] or ["ident", "compare", "horizon", "weights"]
    for p in parts:
        globals()[p]()
