"""Lab 20.3: system identification, measuring the model's numbers instead of guessing them
(book Section 20.8).

    python labs/ch20/sysid/sysid_lab.py [stand|step|chirp|drag|all]

  stand  thrust and torque coefficients from a thrust-stand sweep (Chapter 14's file format;
         by default its SIMULATED example, labs/ch14/results/example_sweep.csv)
  step   motor time constant and delay from ESC rpm telemetry of duty steps
  chirp  roll-axis dynamics from a frequency sweep injected at the mixer in hover,
         the way ArduCopter's SystemID mode does it (SID_AXIS = 10, 'mixer roll')
  drag   rotor (momentum) drag and body drag from the accelerometer in steady flight,
         giving PX4's EKF2_MCOEF / EKF2_BCOEF_X and ArduPilot's EK3_DRAG_MCOEF / _BCOEF_X

Everything except 'stand' flies a 'TRUE' RD-2 hidden in this file (TRUTH below) whose numbers
differ from the CAD-and-datasheet model, as a real drone's do. The identification sees only
logged signals with sensor noise, never TRUTH; at the end it is compared with TRUTH.
Every 'measurement' here is SIMULATED. Replace the logs with your own (Chapter 39).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.optimize import curve_fit, least_squares

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import rd2model as RD  # noqa: E402
from quadsim import model as MD, ctrl as C, sim as S, linear as LN  # noqa: E402

OUT = RD.RESULTS / "sysid.json"
NOM = MD.Params()
# The hidden truth: wires, screws and glue the CAD missed (+12 % roll inertia, +9 % pitch),
# a propeller 3.5 % weaker (Ch 14's example), heavier rotor bells (+20 %), more rotor drag.
TRUTH = NOM.copy(inertia=NOM.inertia * np.array([[1.12, 1, 1.05], [1, 1.09, 1], [1.05, 1, 1.05]]),
                 k_t=NOM.k_t * 0.965, j_rotor=NOM.j_rotor * 1.20, c_h=NOM.c_h * 1.30,
                 cda=NOM.cda * np.array([0.85, 0.85, 1.0]))
ESC_DELAY = 0.003            # s: DShot frame + ESC processing (ASSUMED)
GYRO_NOISE = 0.03            # rad/s rms: sensor noise + frame vibration after filtering (ASSUMED)
ACC_NOISE = 0.15             # m/s^2 rms, likewise
RNG = np.random.default_rng(20)


# ------------------------------------------------------------------ 1. thrust stand
def stand(path=RD.LABS / "ch14" / "results" / "example_sweep.csv"):
    meta, rows = {}, []
    for line in Path(path).read_text().splitlines():
        if line.startswith("#"):
            k, v = line[1:].strip().split("=")
            meta[k] = float(v)
        elif line and not line[0].isalpha():
            rows.append([float(x) for x in line.split(",")])
    a = np.array(rows)
    rpm, thrust, torque = a[:, 3], a[:, 1] * 9.807 / 1000, a[:, 2] / 1000
    rho = meta["pressure_kpa"] * 1000 / (287.05 * (meta["air_c"] + 273.15))
    w = rpm * RD.RPM2RAD
    k_t = np.sum(thrust * w ** 2) / np.sum(w ** 4)          # least squares through the origin
    k_q = np.sum(torque * w ** 2) / np.sum(w ** 4)
    fit_t = k_t * w ** 2
    r2 = 1 - np.sum((thrust - fit_t) ** 2) / np.sum((thrust - thrust.mean()) ** 2)
    k_t0, k_q0 = k_t * RD.RHO / rho, k_q * RD.RHO / rho     # to sea-level air
    # the coefficient right at hover speed (C_T falls a little as rpm and Reynolds number rise)
    kh_t = np.interp(RD.W_HOVER, w, thrust / w ** 2) * RD.RHO / rho
    kh_q = np.interp(RD.W_HOVER, w, torque / w ** 2) * RD.RHO / rho
    res = dict(rho=rho, k_t=k_t, k_q=k_q, k_t_sl=k_t0, k_q_sl=k_q0, c=k_q / k_t, r2=r2,
               k_t_hover=kh_t, k_q_hover=kh_q, k_t_ch7=RD.K_T, k_q_ch7=RD.K_Q, w=w.tolist(),
               thrust=thrust.tolist(), torque=torque.tolist())
    print(f"stand: air {rho:.4f} kg/m^3; whole sweep K_T {k_t:.4e} -> {k_t0:.4e} at sea level,"
          f" K_Q {k_q0:.4e}; c = {k_q / k_t * 1000:.2f} mm; R^2 {r2:.5f}")
    print(f"       at hover speed: K_T {kh_t:.4e} ({kh_t / RD.K_T - 1:+.1%} vs Ch 7 data),"
          f" K_Q {kh_q:.4e} ({kh_q / RD.K_Q - 1:+.1%})")
    return res


# ------------------------------------------------------------------ 2. motor steps
def rotor_only(P, u_fun, t_end, dt=2e-4, braking=True):
    """One motor on a stand (no flight): rotor speed for a duty u_fun(t), with ESC delay."""
    P = P.copy(braking=braking)
    w = RD.motor_steady(u_fun(0.0))
    ts, ws = [], []
    t = 0.0
    while t < t_end:
        u = u_fun(max(0.0, t - ESC_DELAY))
        i, _ = MD.electrical(P, np.full(4, u), np.full(4, w))
        w += dt * (P.kt * (i[0] - P.i0) - P.k_q * w * w) / P.j_rotor
        ts.append(t)
        ws.append(w)
        t += dt
    return np.array(ts), np.array(ws)


def step():
    """Small duty steps (0.50 <-> 0.60) give the time constant and the delay; a big cut
    (0.65 -> 0.10) shows what active braking buys."""
    u_lo, u_hi = 0.50, 0.60
    sched = lambda t: u_hi if 0.5 <= t < 1.5 else u_lo     # noqa: E731
    t, w = rotor_only(TRUTH, sched, 2.6)
    # ESC telemetry (bidirectional DShot): 200 Hz, 10 rpm resolution, a little noise
    k = np.arange(0, len(t), int(round(0.005 / (t[1] - t[0]))))
    tt = t[k]
    rpm = np.round((w[k] / RD.RPM2RAD + RNG.normal(0, 8, len(k))) / 10) * 10

    def model(tq, w0, w1, tau, td, t_step):
        y = np.full_like(tq, w0)
        on = tq > t_step + td
        y[on] = w1 + (w0 - w1) * np.exp(-(tq[on] - t_step - td) / tau)
        return y
    fits = {}
    for name, t_step, sl in (("up", 0.5, (tt >= 0.3) & (tt < 1.5)),
                             ("down", 1.5, (tt >= 1.3) & (tt < 2.6))):
        f = lambda tq, w0, w1, tau, td: model(tq, w0, w1, tau, td, t_step)   # noqa: E731
        p0 = [rpm[sl][0], rpm[sl][-1], 0.08, 0.002]
        p, _ = curve_fit(f, tt[sl], rpm[sl], p0=p0, bounds=([0, 0, 0.005, 0], [2e4, 2e4, 2, 0.05]))
        fits[name] = dict(rpm0=p[0], rpm1=p[1], tau=p[2], delay=p[3])
    w_mid = 0.5 * (RD.motor_steady(u_lo) + RD.motor_steady(u_hi))
    tau_nom = RD.motor_tau(w_mid)
    tau_truth = tau_nom * TRUTH.j_rotor / NOM.j_rotor
    out = dict(fits=fits, t=tt.tolist(), rpm=rpm.tolist(), tau_nominal=tau_nom, tau_truth=tau_truth)
    print(f"step: tau up {fits['up']['tau'] * 1000:.1f} ms, down {fits['down']['tau'] * 1000:.1f} ms,"
          f" delay {fits['up']['delay'] * 1000:.1f} ms (CAD/datasheet model {tau_nom * 1000:.1f} ms;"
          f" truth {tau_truth * 1000:.1f} ms: 20 % heavier rotor)")
    cut = lambda t: 0.10 if t >= 0.2 else 0.65             # noqa: E731
    for brake in (True, False):
        t2, w2 = rotor_only(TRUTH, cut, 1.2, braking=brake)
        r2 = w2 / RD.RPM2RAD
        half = 0.5 * (r2[0] + r2[-1])
        t_half = t2[np.argmax(r2 < half)] - 0.2 - ESC_DELAY
        out["cut_brake" if brake else "cut_free"] = dict(t=t2[::25].tolist(), rpm=r2[::25].tolist(),
                                                         t_half=t_half)
        print(f"  cut 0.65 -> 0.10 {'with' if brake else 'without'} active braking: halfway down in"
              f" {t_half * 1000:.0f} ms")
    return out


# ------------------------------------------------------------------ 3. chirp at the mixer
def ap_chirp(t, t_rec=40.0, f0=0.5, f1=20.0, fade_in=4.0, fade_out=1.0, mag=0.12):
    """ArduPilot's Chirp::update() (libraries/AP_Math/chirp.cpp) in Python, no dwell."""
    w0, w1 = 2 * math.pi * f0, 2 * math.pi * f1
    B = math.log(w1 / w0)
    if t <= 0 or t > t_rec:
        return 0.0, w1 / (2 * math.pi) if t > t_rec else f0
    if t <= fade_in:
        win = 0.5 - 0.5 * math.cos(math.pi * t / fade_in)
    elif t <= t_rec - fade_out:
        win = 1.0
    else:
        win = 0.5 - 0.5 * math.cos(math.pi * (t - (t_rec - fade_out)) / fade_out + math.pi)
    freq = w0 * math.exp(B * t / t_rec)
    return win * mag * math.sin(w0 * t_rec / B * (math.exp(B * t / t_rec) - 1)), freq / (2 * math.pi)


def true_roll_frf(freqs):
    """The answer the chirp should find: TRUTH linearised at its own hover, driven through the
    controller's (nominal) mixer and thrust map, from roll command (N m) to roll rate."""
    x0, u0 = LN.trim_hover(TRUTH)
    A, B = LN.jacobians(TRUTH, x0, u0)
    c = C.Cascade(NOM)
    slope = np.interp(u0, c.duty_tab, np.gradient(c.thrust_tab, c.duty_tab))
    b = B @ (c.alloc.mix[:, 1] / slope)                  # duty change per N m of roll command
    H = np.array([np.linalg.solve(2j * math.pi * f * np.eye(len(A)) - A, b)[9] for f in freqs])
    om = np.linalg.solve(-A[12:, 12:], b[12:])           # rotor speeds after they settle
    return H, float(A[9, 12:] @ om + b[9])               # FRF, and roll acceleration per N m


def chirp(t_rec=40.0):
    ctrl = C.Cascade(NOM)                         # the controller believes the CAD numbers
    t0 = 2.0
    ctrl.inject = lambda t: [0.0, ap_chirp(t - t0, t_rec)[0], 0.0, 0.0]
    sim = S.Sim(TRUTH, MD.state0([0, 0, -10.0]), dt=0.001)
    log = sim.run(t0 + t_rec + 1.0, ctrl, lambda t: {"pos": [0.0, 0.0, -10.0], "yaw": 0.0})
    t = log["t"]
    sel = (t > t0) & (t < t0 + t_rec)
    u = log["cmd"][sel, 1]                         # roll moment the mixer was asked for, N m
    y = log["w"][sel, 0] + RNG.normal(0, GYRO_NOISE, sel.sum())   # gyro roll rate, rad/s
    fs = 1 / (t[1] - t[0])
    nper = 8192
    f, Puu = signal.welch(u, fs, nperseg=nper)
    _, Puy = signal.csd(u, y, fs, nperseg=nper)
    _, coh = signal.coherence(u, y, fs, nperseg=nper)
    H = Puy / Puu
    use = (f > 0.6) & (f < 15) & (coh > 0.7)

    def G(par, ff):
        k, lp, tau, td = par
        s = 2j * math.pi * ff
        return k * np.exp(-s * td) / ((s - lp) * (tau * s + 1))

    def resid(par):
        e = (G(par, f[use]) - H[use]) / np.abs(H[use])
        return np.concatenate([e.real, e.imag])
    fit = least_squares(resid, [60.0, -1.0, 0.08, 0.003],
                        bounds=([1, -20, 0.005, 0], [1000, 0, 0.5, 0.05]))
    k, lp, tau, td = fit.x
    band = (f > 0.3) & (f < 25)
    H_true, k_true = true_roll_frf(f[band])
    I = NOM.inertia
    k_cad = I[2, 2] / (I[0, 0] * I[2, 2] - I[0, 2] ** 2)  # what the CAD model predicts
    res = dict(k=k, lp=lp, tau=tau, td=td, ixx_apparent=1 / k, k_true=k_true, k_cad=k_cad,
               ixx_true=TRUTH.inertia[0, 0], ixx_cad=NOM.inertia[0, 0],
               f=f[band].tolist(), H_re=H[band].real.tolist(), H_im=H[band].imag.tolist(),
               Ht_re=H_true.real.tolist(), Ht_im=H_true.imag.tolist(), coh=coh[band].tolist(),
               t=t[sel][::5].tolist(), u=u[::5].tolist(), y=y[::5].tolist())
    print(f"chirp: K {k:.2f} rad/s^2 per N m (apparent Ixx {1 / k:.5f} kg m^2); hidden truth {k_true:.2f}"
          f" ({k / k_true - 1:+.1%}); CAD model {k_cad:.2f} ({k_cad / k_true - 1:+.1%});"
          f" Lp {lp:.2f} 1/s, tau {tau * 1000:.0f} ms, delay {td * 1000:.1f} ms")
    return res


# ------------------------------------------------------------------ 4. drag
def drag(speeds=(1, 2, 3, 4, 5, 6, 7, 8, 9, 10), hold=7.0):
    v_air, a_x = [], []
    for v in speeds:
        ctrl = C.Cascade(NOM, v_max=12.0)
        sim = S.Sim(TRUTH, MD.state0([0, 0, -20.0]), dt=0.002)
        log = sim.run(hold, ctrl, lambda t: {"vel": [float(v), 0.0, 0.0], "yaw": 0.0})
        sel = log["t"] > hold - 3.0
        # body-frame airspeed along x (calm air: the drone's own velocity, rotated into the body)
        R = [MD._dcm(q) for q in log["q"][sel]]
        vb = np.array([Ri.T @ vi for Ri, vi in zip(R, log["v"][sel])])
        ax = log["acc"][sel, 0] + RNG.normal(0, ACC_NOISE, sel.sum())
        v_air.append(vb[:, 0].mean())
        a_x.append(ax.mean())
    v_air, a_x = np.array(v_air), np.array(a_x)
    X = np.column_stack([v_air, v_air ** 2])
    (mu, beta), *_ = np.linalg.lstsq(X, -a_x, rcond=None)
    cda = 2 * NOM.mass * beta / RD.RHO
    mu_true = TRUTH.c_h * 4 * RD.W_HOVER / NOM.mass
    res = dict(v=v_air.tolist(), a=a_x.tolist(), mu=mu, cda=cda, bcoef=NOM.mass / cda,
               mu_true=mu_true, cda_true=TRUTH.cda[0], mu_nom=RD.MU_ROTOR, cda_nom=RD.CDA_XY)
    print(f"drag: mu {mu:.4f} 1/s (truth {mu_true:.4f}, model {RD.MU_ROTOR}); C_D A {cda:.4f} m^2 "
          f"(truth {TRUTH.cda[0]:.4f}); set EKF2_MCOEF = EK3_DRAG_MCOEF = {mu:.3f}, "
          f"EKF2_BCOEF_X = EK3_DRAG_BCOEF_X = {NOM.mass / cda:.1f} kg/m^2")
    return res


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    res = json.loads(OUT.read_text()) if OUT.exists() else {}
    for name, fn in (("stand", stand), ("step", step), ("chirp", chirp), ("drag", drag)):
        if which in (name, "all"):
            res[name] = fn()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
