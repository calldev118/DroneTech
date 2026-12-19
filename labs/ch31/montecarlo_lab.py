"""Lab 31.3: Monte Carlo. Where does RD-2 come down if its GNSS fails at 30 m?

    tools/sitl/venv/bin/python labs/ch31/montecarlo_lab.py      # about 10 minutes
    tools/sitl/venv/bin/python labs/ch31/montecarlo_lab.py --cheap-only   # seconds

R128 and R180: on losing GNSS, RD-2's estimator fails safe and RD-2 lands where it is.
"Where it is" moves with the wind: it is that drift that a safety buffer must cover.

Two models of the same event, as industry uses them:
  * the expensive one: ArduCopter 4.7.3 SITL, the corrected RD-2 (Lab 31.1), Dryden gusts
    driven in (Lab 31.2). RD-2 holds at 30 m, GNSS is switched off (SIM_GPS1_ENABLE 0),
    the EKF failsafe lands it, and SIMSTATE gives the true touchdown point. N_SITL runs,
    each with a fresh simulator, one at a time;
  * the cheap one: a level point mass with Chapter 20's drag (rotor drag mu m v and body
    drag 0.5 rho CdA v^2), carried by the same kind of wind, 10,000 runs in seconds.
The wind for every run is drawn at random: mean speed uniform from 0 to 8 m/s (R5's limit:
RD-2 does not launch in more), direction uniform, a fresh Dryden series. ASSUMED: a
uniform speed, no change of wind with height.

The cheap model is run on the very same winds as the SITL runs and fitted to them:
    SITL touchdown (vector) = k x cheap touchdown + b + scatter,
where b is the drift that has nothing to do with wind. In SITL it comes from the simulated
gyro drift (SIM_DRIFT_SPEED, 0.05 deg/s per minute by default): with GNSS gone, the tilt
estimate is about half a degree out and RD-2 slides downhill (the "calm" run below shows
it). SITL's drift has the same timing in every run, so b points the same way every time;
in a real aircraft it could point anywhere, so the 10,000 cheap runs give b a random
direction (ASSUMED). The calibrated cheap model then gives the percentiles that one cannot
afford to find with SITL alone. Writes results/montecarlo.json and .npz.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
import dryden as D                               # noqa: E402
import rd2_frame as F                            # noqa: E402

RD = F.RD
RES = HERE / "results"
ALT = 30.0
N_SITL = 30
N_CHEAP = 10000
V_MAX = 8.0
RHO = 1.20                                      # kg/m^3 at the Delhi home, 216 m (ISA)
DT = 0.05


def draw(n, rng):
    """Random winds: mean speed, the direction it comes from, a gust seed."""
    return (rng.uniform(0, V_MAX, n), rng.uniform(0, 360, n),
            rng.integers(0, 2 ** 31, n))


def gusts_ar1(speed, n_steps, rng):
    """Cheap gusts: along- and cross-wind AR(1) series with Dryden's sigma_u and L_u/V at
    20 m (the second-order cross-wind filter is approximated by the first-order one)."""
    out = np.zeros((len(speed), n_steps, 2))
    for k, v in enumerate(speed):
        if v <= 0.1:
            continue
        s = D.sigmas(v, 20.0)
        a = math.exp(-DT * v / s["L_u"])
        e = rng.normal(size=(n_steps, 2)) * s["sigma_u"] * math.sqrt(1 - a * a)
        x = np.zeros(2)
        for i in range(n_steps):
            x = a * x + e[i]
            out[k, i] = x
    return out


def cheap(speed, frm, t_fs, t_desc, gust=None):
    """Level point mass with Chapter 20's drag; it holds still until t_fs, then drifts until
    t_fs + t_desc. Returns touchdown north, east (m) for every run, vectorised."""
    n_steps = int(math.ceil((t_fs + t_desc) / DT))
    a = np.radians(frm)
    to = -np.stack([np.cos(a), np.sin(a)], axis=1)            # direction the air moves
    across = np.stack([-to[:, 1], to[:, 0]], axis=1)
    p = np.zeros((len(speed), 2))
    v = np.zeros((len(speed), 2))
    k_lin = RD.MU_ROTOR                                       # 1/s
    k_q = 0.5 * RHO * RD.CDA_XY / RD.MASS                     # 1/m
    for i in range(n_steps):
        t = i * DT
        w = speed[:, None] * to
        if gust is not None:
            gi = gust[:, min(i, gust.shape[1] - 1)]
            w = w + gi[:, :1] * to + gi[:, 1:2] * across
        if t < t_fs:
            continue
        r = w - v
        acc = k_lin * r + k_q * np.linalg.norm(r, axis=1)[:, None] * r
        v = v + acc * DT
        p = p + v * DT
    return p


def sitl_run(i, speed, frm, seed):
    import sitl31 as S
    import wind_lab as WL
    sim = S.SITL(f"mc{i % 2}", F.frame_json(), speedup=10)
    with sim as s:
        s.ready()
        s.takeoff(ALT)
        for k, v in dict(SIM_WIND_T=1, SIM_WIND_TC=0.1, SIM_WIND_TURB=0).items():
            s.set_param(k, v)
        drv = WL.Driver(s, float(speed), int(seed) % 100000, from_deg=float(frm),
                        t_end=140.0)
        s.on_tick = drv
        hp = (s.s["en"], s.s["ee"])
        s.goto(hp[0], hp[1], ALT)
        s.run_for(20.0)
        n0, e0, t0 = s.s["n"], s.s["e"], s.s["t"]
        k0 = len(drv.log)
        s.set_param("SIM_GPS1_ENABLE", 0, check=False)
        landed = s.run_until(lambda st: not st["armed"], 150)
        T = s.table(t0)
        hit = next((t for t, x in s.texts if t >= t0 and "Hit ground" in x), None)
        fs = next((t for t, x in s.texts if t >= t0 and "EKF Failsafe" in x), None)
        k_hit = np.searchsorted(T["t"], hit) if hit else len(T["t"]) - 1
        lg = np.array(drv.log[k0:])
    return dict(speed=float(speed), frm=float(frm), seed=int(seed), landed=bool(landed),
                n=float(T["n"][k_hit] - n0), e=float(T["e"][k_hit] - e0),
                t_fs=None if fs is None else round(fs - t0, 2),
                t_hit=None if hit is None else round(hit - t0, 2),
                wind_t=(lg[:, 0] - t0).tolist(), wind_n=lg[:, 1].tolist(),
                wind_e=lg[:, 2].tolist())


def paired_cheap(r, t_fs, t_desc):
    """The cheap model on exactly the wind that SITL flew (resampled to DT)."""
    t = np.arange(0, t_fs + t_desc + DT, DT)
    wn = np.interp(t, r["wind_t"], r["wind_n"])
    we = np.interp(t, r["wind_t"], r["wind_e"])
    a = math.radians(r["frm"])
    to = -np.array([math.cos(a), math.sin(a)])
    across = np.array([-to[1], to[0]])
    gust = np.zeros((1, len(t), 2))
    g_n, g_e = wn - r["speed"] * to[0], we - r["speed"] * to[1]
    gust[0, :, 0] = g_n * to[0] + g_e * to[1]
    gust[0, :, 1] = g_n * across[0] + g_e * across[1]
    p = cheap(np.array([r["speed"]]), np.array([r["frm"]]), t_fs, t_desc, gust)
    return p[0]


def percentiles(d):
    return {f"p{q}": float(np.percentile(d, q)) for q in (50, 90, 95, 99)} | {
        "max": float(np.max(d))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cheap-only", action="store_true")
    a = ap.parse_args()
    RES.mkdir(exist_ok=True)
    t_all = time.time()
    rng = np.random.default_rng(31)
    out = {"alt_m": ALT, "v_max": V_MAX, "rho": RHO, "mu": RD.MU_ROTOR, "cda": RD.CDA_XY}
    old = RES / "montecarlo.json"
    sitl = json.loads(old.read_text())["sitl"] if (a.cheap_only and old.exists()) else []
    if not a.cheap_only:
        sp, fr, sd = draw(N_SITL, rng)
        for i in range(N_SITL):
            r = sitl_run(i, sp[i], fr[i], sd[i])
            sitl.append(r)
            print(f"  SITL {i + 1:2d}/{N_SITL}: {r['speed']:.1f} m/s from {r['frm']:5.1f}: "
                  f"{math.hypot(r['n'], r['e']):6.1f} m, failsafe {r['t_fs']} s, "
                  f"touchdown {r['t_hit']} s")
    else:
        draw(N_SITL, rng)                                    # keep the same random stream
    ok = [r for r in sitl if r["landed"] and r["t_hit"] and r["t_fs"]]
    t_fs = float(np.median([r["t_fs"] for r in ok]))
    t_desc = float(np.median([r["t_hit"] - r["t_fs"] for r in ok]))
    d_s = np.array([math.hypot(r["n"], r["e"]) for r in ok])
    pc = np.array([paired_cheap(r, t_fs, t_desc) for r in ok])
    ps = np.array([[r["n"], r["e"]] for r in ok])
    d_c = np.hypot(pc[:, 0], pc[:, 1])
    # least squares, both axes at once: [n_s; e_s] = k [n_c; e_c] + [b_n; b_e]
    A = np.zeros((2 * len(ok), 3))
    A[0::2, 0], A[1::2, 0] = pc[:, 0], pc[:, 1]
    A[0::2, 1], A[1::2, 2] = 1.0, 1.0
    y = ps.reshape(-1)
    (k, b_n, b_e), *_ = np.linalg.lstsq(A, y, rcond=None)
    res = (y - A @ (k, b_n, b_e)).reshape(-1, 2)
    sig = float(np.sqrt(np.mean(res ** 2)))                 # per axis, m
    pred = pc * k + (b_n, b_e)
    d_fit = np.hypot(pred[:, 0], pred[:, 1])
    b = math.hypot(b_n, b_e)
    out |= {"sitl": sitl, "t_fs": t_fs, "t_desc": t_desc,
            "paired": dict(d_sitl=d_s.tolist(), d_cheap=d_c.tolist(), d_fit=d_fit.tolist(),
                           k=float(k), b_n=float(b_n), b_e=float(b_e), b=b, sigma=sig,
                           r2=float(1 - np.sum(res ** 2) / np.sum((y - y.mean()) ** 2)))}
    print(f"t_fs {t_fs:.1f} s, descent {t_desc:.1f} s, k {k:.3f}, b ({b_n:.1f}, "
          f"{b_e:.1f}) m, scatter {sig:.1f} m per axis, R2 {out['paired']['r2']:.3f}")
    # ---- 10,000 cheap runs
    sp, fr, sd = draw(N_CHEAP, rng)
    t0 = time.time()
    n_steps = int(math.ceil((t_fs + t_desc) / DT))
    gust = gusts_ar1(sp, n_steps, rng)
    p = cheap(sp, fr, t_fs, t_desc, gust)
    d_raw = np.hypot(p[:, 0], p[:, 1])
    th = rng.uniform(0, 2 * np.pi, N_CHEAP)                   # b in any direction
    pcal = k * p + b * np.stack([np.cos(th), np.sin(th)], axis=1) \
        + rng.normal(0, sig, (N_CHEAP, 2))
    d_cal = np.hypot(pcal[:, 0], pcal[:, 1])
    # the same, with SITL's b exactly as SITL had it (fixed direction): a check
    pfix = k * p + (b_n, b_e) + rng.normal(0, sig, (N_CHEAP, 2))
    d_fix = np.hypot(pfix[:, 0], pfix[:, 1])
    worst = sp > 7.0
    conv = []
    for n in (10, 30, 100, 300, 1000, 3000, 10000):
        boots = [np.percentile(rng.choice(d_cal[:n], n), 99) for _ in range(200)]
        conv.append(dict(n=n, p99=float(np.percentile(d_cal[:n], 99)),
                         lo=float(np.percentile(boots, 2.5)),
                         hi=float(np.percentile(boots, 97.5))))
    out |= {"cheap_seconds": round(time.time() - t0, 2),
            "raw": percentiles(d_raw), "calibrated": percentiles(d_cal),
            "calibrated_fixed_b": percentiles(d_fix),
            "calibrated_7_to_8": percentiles(d_cal[worst]), "sitl_pct": percentiles(d_s),
            "convergence_p99": conv, "wall_s": round(time.time() - t_all, 1)}
    for kk in ("raw", "calibrated", "calibrated_fixed_b", "calibrated_7_to_8", "sitl_pct"):
        print(f"  {kk:18s}", {q: round(v, 1) for q, v in out[kk].items()})
    (RES / "montecarlo.json").write_text(json.dumps(out, indent=1, default=float))
    np.savez_compressed(RES / "montecarlo.npz", n=pcal[:, 0], e=pcal[:, 1], speed=sp,
                        frm=fr, d_cal=d_cal, d_raw=d_raw,
                        sitl_n=[r["n"] for r in ok], sitl_e=[r["e"] for r in ok],
                        sitl_speed=[r["speed"] for r in ok])
    print("wall", out["wall_s"], "s")


if __name__ == "__main__":
    main()
