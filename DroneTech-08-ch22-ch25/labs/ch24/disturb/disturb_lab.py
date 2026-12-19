"""Lab 24.2, part 2 (Sections 24.3, 24.5, 24.6 and 24.8): unknown forces, three cures.

  payload   RD-2 hooks a 0.6 kg parcel at 3 s and drops it at 11 s (hover at 10 m).
            Cures: integral action (fixed mass), adaptive mass (gradient law), disturbance
            observer; and ArduPilot (Chapter 23's rd2fc) for reference.
  wind      hover and a figure-eight in 8 m/s gusty wind: integral action vs disturbance
            observer; the observer's estimate against the true air force
  flatness  the fast figure-eight (11 s lap, lean limit 40 deg): no feed-forward, flatness
            feed-forward without drag, with Chapter 20's drag model
  learn     fly a slow lap (16 s), learn the drag from the log (physics-shaped least squares
            and a small neural network), then fly the fast lap (11 s, 8 m/s) and a bigger
            figure-eight (18 m lobes, 15 s, 10.5 m/s) with each in the feed-forward

Run:  python labs/ch24/disturb/disturb_lab.py [payload|wind|flatness|learn]   (about 10 min)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import acl                                                        # noqa: E402
from rd2adv import direct as D, learn as L, outer as O, plant as PL, traj as TR  # noqa: E402

E3 = np.array([0.0, 0.0, 1.0])


def payload():
    res, arrays = {}, {}

    def events():
        return [(3.0, lambda s: setattr(s.P, "mass", PL.MASS + 0.6)),
                (11.0, lambda s: setattr(s.P, "mass", PL.MASS))]
    tr = TR.Hover()
    cases = {"integral": dict(), "adaptive": dict(adapt=True, pos_ki=0.0),
             "observer": dict(dob=True)}
    for name, kw in cases.items():
        c = D.DirectFC(tr, inner="indi", pos_wn=1.6, att_p=6.0, rate_k=15.0, **kw)
        log, _ = acl.fly(c, 19.0, lambda t: {}, events=events())
        res[name], arrays = summarise(name, log, c, arrays)
    # ArduPilot: integrator + hover-throttle learning (Chapter 23)
    fc = acl.FC.FlightController(acl.fcl.params(**acl.fcl.RD2_RATE, HOVER_LEARN=True), acl.DT,
                                 acl.MD.Params())
    log, _ = acl.fly(fc, 19.0, lambda t: {"mode": "pos", "pos": (0, 0, -10.0), "yaw": 0.0},
                     events=events())
    res["ardupilot"], arrays = summarise("ardupilot", log, None, arrays)
    for k, v in res.items():
        print(f"payload {k:9s}: sinks {v['dip_cm']:5.1f} cm on pick-up, rises {v['rise_cm']:5.1f} cm"
              f" on drop; back within 5 cm after {v['recover_s']:4.1f} s;"
              f" mass estimate at 10 s {v.get('m_hat_10', float('nan')):.2f} kg")
    acl.save("payload", res, **arrays)


def summarise(name, log, c, arrays):
    t, z = log["t"], log["p"][:, 2]
    e = z + 10.0                                     # + = below target (NED)
    pick = (t >= 3.0) & (t < 11.0)
    drop = t >= 11.0
    back = t[pick][np.where(np.abs(e[pick]) > 0.05)[0][-1]] - 3.0 if np.any(np.abs(e[pick]) > 0.05) else 0.0
    out = dict(dip_cm=float(e[pick].max() * 100), rise_cm=float(-e[drop].min() * 100),
               recover_s=float(back))
    if c is not None:
        cl = c.ctl_log()
        out["m_hat_10"] = float(np.interp(10.0, cl["t"], cl["m_hat"]))
        arrays[name + "_m_hat"], arrays[name + "_ct"] = cl["m_hat"], cl["t"]
    arrays[name + "_t"], arrays[name + "_z"] = t[::4], z[::4]
    return out, arrays


def wind():
    res, arrays = {}, {}
    tr8 = TR.FigureEight(a=10.0, period=14.0, h=10.0, ramp=4.0, t0=1.0)
    for traj_name, tr, t_end in (("hover", TR.Hover(), 30.0), ("eight", tr8, 33.0)):
        for name, kw in (("integral", dict()), ("observer", dict(dob=True))):
            c = D.DirectFC(tr, inner="indi", pos_wn=1.6, att_p=6.0, rate_k=15.0, **kw)
            log, _ = acl.fly(c, t_end, lambda t: {}, wind_fn=acl.wind(8.0, t_end=t_end + 1))
            m = acl.track_metrics(log, tr, t0=5.0)
            out = dict(rms_cm=m["rms"] * 100, max_cm=m["max"] * 100, rms_h_cm=m["rms_h"] * 100)
            if kw.get("dob"):
                # the true air force: total force minus rotor thrust, from the simulator
                cl = c.ctl_log()
                ta = log["t"]
                true = []
                for k in range(len(ta)):
                    f = acl.MD.forces(acl.MD.Params(), np.concatenate([log["p"][k], log["v"][k],
                                       log["q"][k], log["w"][k], log["om"][k]]), log["u"][k],
                                      log["wind"][k])
                    rotor = np.array([0, 0, -(PL.RD.K_T * log["om"][k] ** 2).sum()])
                    true.append(f["R"] @ (f["F"] - rotor))     # what the observer should see
                true = np.array(true)
                est = np.array([np.interp(ta, cl["t"], cl["d_hat"][:, i]) for i in range(3)]).T
                mm = ta >= 5.0
                out["est_err_rms_N"] = float(np.sqrt(np.mean(np.sum((est[mm] - true[mm]) ** 2, 1))))
                out["true_rms_N"] = float(np.sqrt(np.mean(np.sum(true[mm] ** 2, 1))))
                arrays[f"{traj_name}_true"], arrays[f"{traj_name}_est"] = true[::4], est[::4]
                arrays[f"{traj_name}_ta"] = ta[::4]
            res[f"{traj_name}_{name}"] = out
            print(f"wind {traj_name:5s} {name:8s}: rms {out['rms_cm']:5.1f} cm, max {out['max_cm']:5.1f} cm"
                  + (f"; observer error {out['est_err_rms_N']:.2f} N rms of {out['true_rms_N']:.2f} N"
                     if "est_err_rms_N" in out else ""))
    acl.save("wind", res, **arrays)


FAST = dict(a=10.0, period=11.0, h=10.0, ramp=4.0, t0=1.0)


def fly_eight(drag, ff=True, period=11.0, laps=2, a=10.0):
    tr = TR.FigureEight(**dict(FAST, period=period, a=a))
    c = D.DirectFC(tr, inner="indi", pos_wn=2.2, att_p=8.0, rate_k=18.0, ff=ff, drag=drag)
    t_end = 1 + 4 + laps * period
    log, _ = acl.fly(c, t_end, lambda t: {})
    return acl.track_metrics(log, tr, t0=5.0), log, tr


def flatness():
    res, arrays = {}, {}
    for name, ff, drag in (("none", False, None), ("flat_nodrag", True, None),
                           ("flat_drag", True, D.DragModel())):
        m, log, tr = fly_eight(drag, ff)
        res[name] = m
        arrays[name + "_t"], arrays[name + "_p"] = log["t"][::4], log["p"][::4]
        arrays[name + "_ref"] = np.array([tr(t)[0] for t in log["t"][::4]])
        print(f"flatness {name:12s}: rms {m['rms'] * 100:5.1f} cm (horizontal {m['rms_h'] * 100:5.1f}),"
              f" max {m['max'] * 100:5.1f} cm, lean max {m['tilt_max']:4.1f} deg")
    acl.save("flatness", res, **arrays)


def learn():
    res, arrays = {}, {}
    # training flight: the slow lap, no drag model (what you can fly safely on day one)
    m_tr, log_tr, _ = fly_eight(None, ff=True, period=16.0, laps=2)
    t, v, d = L.residual_force(log_tr)
    keep = t >= 3.0
    v, d = v[keep], d[keep]
    phys = L.PhysDrag().fit(v, d)
    mlp = L.MLP().fit(v, d)
    res["train"] = dict(samples=int(len(v)), speed_max=float(np.linalg.norm(v, axis=1).max()),
                        phys=phys.describe(), mlp_weights=mlp.n_weights(), mlp_loss=mlp.loss)
    print(f"learn: {len(v)} samples, speeds up to {res['train']['speed_max']:.1f} m/s;"
          f" physics fit {phys.describe()}; network {mlp.n_weights()} weights")
    # how well each predicts the drag at speeds it has and has not seen
    truth = D.DragModel()
    speeds = np.linspace(0, 10, 41)
    for name, mdl in (("chapter20", truth), ("phys", phys), ("mlp", mlp)):
        arrays[f"curve_{name}"] = np.array([mdl.force(np.array([s, 0, 0]))[0] for s in speeds])
    arrays["curve_speed"] = speeds
    arrays["train_v"], arrays["train_d"] = v[::5], d[::5]
    for name, mdl in (("none", None), ("chapter20", truth), ("phys", phys), ("mlp", mlp)):
        for key, a, period in (("small", 10.0, 11.0), ("big", 18.0, 15.0)):
            m, log, tr = fly_eight(mdl, ff=True, period=period, laps=1, a=a)
            m["top_speed"] = float(np.linalg.norm(log["v"], axis=1).max())
            res[f"{name}_{key}"] = m
            print(f"learn fly {name:9s} {key:5s} eight: rms {m['rms'] * 100:5.1f} cm,"
                  f" max {m['max'] * 100:5.1f} cm, top speed"
                  f" {np.linalg.norm(log['v'], axis=1).max():.1f} m/s")
    acl.save("learn", res, **arrays)


if __name__ == "__main__":
    for p in sys.argv[1:] or ["payload", "wind", "flatness", "learn"]:
        globals()[p]()
