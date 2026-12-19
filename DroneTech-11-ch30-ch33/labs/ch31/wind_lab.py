"""Lab 31.2: wind in SITL, and whether RD-2 meets R5 and R35.

    tools/sitl/venv/bin/python labs/ch31/wind_lab.py           # about 5 minutes

Part A (Python only, a few seconds). ArduPilot's SITL turbulence, written out exactly as
libraries/SITL/SIM_Aircraft.cpp computes it at the simulator's 1,200 Hz (SIM_RATE_HZ),
against the Dryden model that Chapter 20's simulator uses (labs/ch20/quadsim/wind.py),
both with the same standard deviation. Where does each put its energy?

The Dryden gusts come from dryden.py: Chapter 20's generator with its sqrt(pi) put
right (this lab found the error; see dryden.py).

Part B (SITL, the corrected RD-2 of Lab 31.1, speed-up 5). RD-2 holds position at 20 m in
Guided for 60 s in six winds:
    calm | 8 m/s, SITL's default height profile | 8 m/s at full strength (SIM_WIND_T 1)
    | 8 m/s + SIM_WIND_TURB | 8 m/s + Dryden gusts | 12 m/s + Dryden gusts.
The Dryden gusts are *driven into* SITL by this script: ten times a second of simulated
time it sets SIM_WIND_SPD, SIM_WIND_DIR and SIM_WIND_DIR_Z to the next sample of a Dryden
series, with SIM_WIND_TC at its smallest (0.1 s). For each wind: the true position error
(SIMSTATE against the hold point), the lean, and the busiest motor's thrust (R35 asks for
at most 10 deg of lean and at least 40 % of full thrust in reserve in 8 m/s).
Part C (Chapter 20's own simulator, about 30 s): Lab 20.1's 40 s hover in 8 m/s gusty
wind, with Chapter 20's gusts and with the corrected ones: what does the error change?
Writes results/wind.json and results/wind_series.npz.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
sys.path.insert(0, str(ROOT / "labs" / "ch20"))
import dryden as D                               # noqa: E402  corrected gusts
import rd2_frame as F                            # noqa: E402
import sitl31 as S                               # noqa: E402

RES = HERE / "results"
ALT = 20.0
HOLD = 60.0                                     # s of simulated time per wind
FROM = 270.0                                    # wind from the west
E_EXPO, SPIN_MIN, SPIN_MAX = 0.07, 0.15, 0.95   # RD-2's MOT_THST_EXPO and spin range


# ------------------------------------------------------------------ part A: spectra
def sitl_turbulence(sigma, t_end, rate=1200.0, seed=1):
    """SIM_Aircraft::update_wind's turbulence, step by step: a first-order IIR (0.98) of
    white noise scaled by 10 sigma, and an azimuth that moves by 2*rand() degrees every
    step. rand() is up to 2^31 - 1, so the azimuth is a fresh random angle every step."""
    rng = np.random.default_rng(seed)
    n = int(t_end * rate)
    a = 0.98
    h = signal.lfilter([10 * sigma * (1 - a)], [1, -a], rng.normal(size=n))
    v = signal.lfilter([10 * sigma * (1 - a)], [1, -a], rng.normal(size=n))
    az = rng.uniform(0, 2 * np.pi, n)
    return np.arange(n) / rate, h * np.cos(az), h * np.sin(az), v, h


def spectra(sigma=1.44, w20=8.0, t_end=600.0):
    t, n_s, e_s, d_s, h_s = sitl_turbulence(sigma, t_end)
    td, g = D.dryden_series(t_end, 0.01, w20, ALT, seed=2)
    out = {}
    for name, x, fs in (("sitl_north", n_s, 1200.0), ("sitl_vertical", d_s, 1200.0),
                        ("sitl_magnitude", h_s, 1200.0), ("dryden_u", g[:, 0], 100.0),
                        ("dryden_w", g[:, 2], 100.0)):
        f, p = signal.welch(x, fs=fs, nperseg=int(fs * 100))
        var = np.trapezoid(p, f)
        low = np.trapezoid(p[f <= 1.0], f[f <= 1.0])
        out[name] = dict(std=float(np.std(x)), var_below_1hz=float(low / var),
                         f=f[1:], p=p[1:])
    out["sitl_tau_s"] = -1 / (1200.0 * math.log(0.98))
    lu = ALT / 0.3048 / (0.177 + 0.000823 * ALT / 0.3048) ** 1.2 * 0.3048
    out["dryden_Lu_m"], out["dryden_corner_hz"] = lu, w20 / lu / (2 * math.pi)
    return out


# ------------------------------------------------------------------ part B: SITL
def thrust_fraction(pwm):
    """Motor PWM to the fraction of full thrust, through RD-2's spin range and thrust curve."""
    a = (np.asarray(pwm, float) - 1000) / 1000
    thr = np.clip((a - SPIN_MIN) / (SPIN_MAX - SPIN_MIN), 0, 1)
    return (1 - E_EXPO) * thr + E_EXPO * thr ** 2


class Driver:
    """Sets SITL's wind from a Dryden series, every 0.1 s of simulated time."""

    def __init__(self, sim, mean, seed, from_deg=FROM, t_end=HOLD + 40, gusts=True):
        self.sim, self.next = sim, None
        self.wind = D.Wind(mean, from_deg=from_deg, gusts=gusts, t_end=t_end, dt=0.1,
                           seed=seed, height_m=ALT)
        self.t0, self.log = None, []

    def __call__(self, t):
        if self.t0 is None:
            self.t0, self.next = t, t
        if t < self.next:
            return
        self.next += 0.1
        a = self.wind(t - self.t0)                         # air velocity, NED, m/s
        spd = float(np.linalg.norm(a))
        frm = math.degrees(math.atan2(-a[1], -a[0])) % 360  # where the air comes from
        up = math.degrees(math.asin(max(-1.0, min(1.0, -a[2] / max(spd, 1e-6)))))
        for k, v in (("SIM_WIND_SPD", spd), ("SIM_WIND_DIR", frm), ("SIM_WIND_DIR_Z", up)):
            self.sim.set_param(k, v, check=False)
        self.log.append((t, a[0], a[1], a[2]))


def hold(s, name, params, driver=None):
    """Hold position for HOLD s in the given wind; metrics from the true state."""
    for k, v in params.items():
        s.set_param(k, v)
    hp = (s.s["en"], s.s["ee"])
    s.goto(hp[0], hp[1], ALT)
    tick = driver if driver else None
    s.on_tick = tick
    s.run_for(15.0)                                # let the wind arrive and settle
    t = s.s["t"]
    s.run_for(HOLD)
    s.on_tick = None
    T = s.table(t)
    tn, te = T["n"] - T["n"][0] + (T["en"][0] - hp[0]), T["e"] - T["e"][0] + (T["ee"][0] - hp[1])
    # true horizontal error from the hold point (SIMSTATE is truth, its origin is home)
    err = np.hypot(T["n"] - hp[0], T["e"] - hp[1])
    lean = np.hypot(T["roll"], T["pitch"])
    thr = np.max(np.vstack([thrust_fraction(T[f"m{i}"]) for i in range(1, 5)]), axis=0)
    r = dict(name=name, err_rms_m=float(np.sqrt(np.mean(err ** 2))),
             err_max_m=float(err.max()), alt_err_max_m=float(np.max(np.abs(-T["d"] - ALT))),
             lean_mean_deg=float(lean.mean()), lean_max_deg=float(lean.max()),
             thrust_max=float(thr.max()), reserve_min=float(1 - thr.max()),
             power_w=float(np.mean(T["amp"] * T["volt"])))
    print(f"  {name:28s} err rms {r['err_rms_m']:.2f} max {r['err_max_m']:.2f} m  "
          f"lean {r['lean_mean_deg']:.1f}/{r['lean_max_deg']:.1f} deg  "
          f"thrust max {r['thrust_max']:.2f}")
    series = dict(t=T["t"] - t, err=err, lean=lean, thr=thr)
    del tn, te
    return r, series


def lab201_again():
    """Lab 20.1's hover in 8 m/s gusty wind, with Chapter 20's gusts and corrected ones."""
    import lab201_fly as L
    from quadsim import model as MD, ctrl as C, sim as SM
    out = {}
    for name, cls in (("ch20_gusts", L.W.Wind), ("corrected_gusts", D.Wind)):
        P = MD.Params()
        wind = cls(8.0, from_deg=270.0, gusts=True, t_end=41.0, seed=5)
        sim = SM.Sim(P, MD.state0([0, 0, -10.0], P.n), dt=0.002, wind=wind)
        log = sim.run(40.0, C.Cascade(P), lambda t: {"pos": [0.0, 0.0, -10.0], "yaw": 0.0})
        s = L.summary(log, 0.002)
        err = np.hypot(log["p"][:, 0], log["p"][:, 1])
        out[name] = dict(max_tilt_deg=s["max_tilt_deg"], max_duty=s["max_duty"],
                         err_rms_m=float(np.sqrt(np.mean(err[log["t"] > 5] ** 2))),
                         err_max_m=float(err[log["t"] > 5].max()))
        print("  Lab 20.1 hover,", name, {k: round(v, 3) for k, v in out[name].items()})
    return out


def main():
    RES.mkdir(exist_ok=True)
    t_all = time.time()
    sp = spectra()
    for k in ("sitl_north", "sitl_vertical", "dryden_u", "dryden_w"):
        print(f"  {k:14s} std {sp[k]['std']:.2f} m/s, below 1 Hz {sp[k]['var_below_1hz']:.3f}")
    calm = dict(SIM_WIND_SPD=0, SIM_WIND_TURB=0, SIM_WIND_T=0, SIM_WIND_DIR=FROM,
                SIM_WIND_DIR_Z=0, SIM_WIND_TC=5)
    runs, series = [], {}
    with S.SITL("wind", F.frame_json(), speedup=5) as s:
        s.ready()
        s.takeoff(ALT)
        cases = [
            ("calm", calm, None),
            ("8 m/s, default profile", calm | dict(SIM_WIND_SPD=8), None),
            ("8 m/s, full strength", calm | dict(SIM_WIND_SPD=8, SIM_WIND_T=1), None),
            ("8 m/s + SIM_WIND_TURB 1.44", calm | dict(SIM_WIND_SPD=8, SIM_WIND_T=1,
                                                       SIM_WIND_TURB=1.44), None),
            ("8 m/s + Dryden gusts", calm | dict(SIM_WIND_T=1, SIM_WIND_TC=0.1), (8.0, 3)),
            ("12 m/s + Dryden gusts", calm | dict(SIM_WIND_T=1, SIM_WIND_TC=0.1), (12.0, 4)),
        ]
        for name, p, dry in cases:
            drv = Driver(s, *dry) if dry else None
            r, se = hold(s, name, p, drv)
            if drv:
                lg = np.array(drv.log)
                r["gust_std_u"] = float(np.std(lg[:, 2]))      # east = along the wind
                se["wind_e"] = lg[:, 2]
                se["wind_t"] = lg[:, 0] - lg[0, 0]
            runs.append(r)
            series[name] = se
        for k, v in calm.items():
            s.set_param(k, v)
        s.run_for(10.0)
        s.land_and_wait()
    q20 = lab201_again()
    out = {"software": "ArduCopter 4.7.3 SITL, corrected RD-2 (Lab 31.1)",
           "dryden_check": D.check(t_end=6000.0), "lab201_hover8": q20,
           "spectra": {k: ({kk: vv for kk, vv in v.items() if kk not in ("f", "p")}
                           if isinstance(v, dict) else v) for k, v in sp.items()},
           "runs": runs, "wall_s": round(time.time() - t_all, 1)}
    (RES / "wind.json").write_text(json.dumps(out, indent=1, default=float))
    flat = {}
    for k in ("sitl_north", "sitl_vertical", "dryden_u", "dryden_w"):
        flat[f"psd_{k}_f"], flat[f"psd_{k}_p"] = sp[k]["f"], sp[k]["p"]
    for i, (name, se) in enumerate(series.items()):
        for k, v in se.items():
            flat[f"run{i}_{k}"] = v
    np.savez_compressed(RES / "wind_series.npz", names=np.array(list(series)), **flat)
    print("wall", out["wall_s"], "s")


if __name__ == "__main__":
    main()
