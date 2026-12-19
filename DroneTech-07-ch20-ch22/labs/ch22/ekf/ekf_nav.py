"""Lab 22.3: RD-2's navigation filter, an error-state EKF built like PX4's EKF2 and
ArduPilot's EKF3 (book Sections 22.4 to 22.8 and 22.10).

    python labs/ch22/ekf/ekf_nav.py            # all scenarios on results/flightlog.npz (~1 min)
    python labs/ch22/ekf/ekf_nav.py nominal    # one scenario
    python labs/ch22/ekf/ekf_nav.py --sitl     # on ArduCopter SITL's log, against EKF3

Nominal state (16): attitude quaternion q (body to NED), velocity v and position p (NED, of
the IMU), gyro bias bg, accelerometer bias ba. Error state (15): dtheta (world frame), dv,
dp, dbg, dba. Like EKF2 and EKF3 it
  - predicts at 100 Hz on delta angles and delta velocities summed from 400 Hz IMU samples;
  - lives on a DELAYED time horizon (now minus the GNSS delay): every measurement waits in
    a buffer until the horizon reaches the moment it describes, and is fused there;
  - carries the estimate forward to "now" with an output predictor, a complementary filter
    (time constant 0.25 s, EK3_TAU_OUTPUT / EKF2_TAU_VEL) fed by the latest IMU samples;
  - tests every innovation against a gate (5 standard deviations, as EK3_POS_I_GATE 500)
    before fusing it.
Measurements: GNSS antenna position and velocity (lever arm on the mast), barometric height,
compass heading. Scenarios: nominal, nodelay (GNSS used as if it were current), slip (from
30 s every GNSS timestamp one sample late, like Ingenuity's flight 6), outage (no GNSS from
30 to 45 s), glitch (a 15 m jump for 5 s, with and without the gate).
"""
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "attitude"))
import est as E  # noqa: E402
import attitude as ATT  # noqa: E402

RL = E.RL
I3 = np.eye(3)


class Config(dict):
    """Filter settings. Defaults: EKF3's copter process noise; measurement noise set for
    RD-2's sensors (Section 22.6)."""
    def __init__(self, **kw):
        super().__init__(
            ekf_dt=0.010,                     # EKF2_PREDICT_US 10 ms
            gnss_delay=E.GNSS_DELAY,          # what the filter ASSUMES (true delay is in the log)
            gyro_noise=E.EKF3["GYRO_P_NSE"], acc_noise=E.EKF3["ACC_P_NSE"],
            gbias_noise=E.EKF3["GBIAS_P_NSE"], abias_noise=E.EKF3["ABIAS_P_NSE"],
            gnss_pos_noise=0.7, gnss_vel_noise=0.15, baro_noise=0.5, hdg_noise=math.radians(2.0),
            gate=5.0,                         # standard deviations (EK3_*_I_GATE 500)
            tau_out=0.25,                     # output predictor time constant, s
            lever=E.GNSS_ANT.copy(),
            use_gnss=True, use_baro=True, use_mag=True,
            gnss_off=(None, None),            # outage window (s)
            glitch=None,                      # (t_start, t_end, NED offset m)
            slip=None,                        # (t_start, seconds added to every GNSS timestamp)
            init_from_truth=False)
        self.update(kw)


class ESKF:
    def __init__(self, cfg, q0, p0):
        self.c = cfg
        self.q, self.v, self.p = q0.copy(), np.zeros(3), p0.copy()
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        d = np.r_[[math.radians(5)] * 2, math.radians(15), [0.5] * 3, [3.0] * 3,
                  [math.radians(1.0)] * 3, [0.3] * 3]
        self.P = np.diag(d ** 2)
        self.last_w = np.zeros(3)

    # ---------------------------------------------------------------- prediction
    def predict(self, dang, dvel, dt):
        c = self.c
        w = dang / dt - self.bg
        f = dvel / dt - self.ba
        self.last_w = w
        R = RL.q_to_dcm(self.q)
        a = R @ f + E.G_NED
        self.p = self.p + self.v * dt + 0.5 * a * dt * dt
        self.v = self.v + a * dt
        self.q = RL.q_normalize(RL.q_mul(self.q, E.rotvec_to_q(w * dt)))
        F = np.eye(15)
        F[0:3, 9:12] = -R * dt
        F[3:6, 0:3] = -E.skew(R @ f) * dt
        F[3:6, 12:15] = -R * dt
        F[6:9, 3:6] = I3 * dt
        F[6:9, 0:3] = -0.5 * E.skew(R @ f) * dt * dt      # second-order terms: position
        F[6:9, 12:15] = -0.5 * R * dt * dt                 # also feels tilt and accel bias
        Q = np.zeros(15)
        Q[0:3] = (c["gyro_noise"] * dt) ** 2
        Q[3:6] = (c["acc_noise"] * dt) ** 2
        Q[9:12] = (c["gbias_noise"] * dt) ** 2
        Q[12:15] = (c["abias_noise"] * dt) ** 2
        self.P = F @ self.P @ F.T + np.diag(Q)
        self.P = 0.5 * (self.P + self.P.T)

    # ---------------------------------------------------------------- update
    def update(self, y, H, R, gate=True):
        """Fuse innovation y (measured minus predicted) with Jacobian H. Each component is
        tested first: test ratio = y^2 / (gate^2 S); above 1 the measurement is refused."""
        S = H @ self.P @ H.T + R
        ratio = y ** 2 / ((self.c["gate"] or 5.0) ** 2 * np.diag(S))   # gate 0: report only
        if gate and np.any(ratio > 1.0):
            return ratio, False
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ y
        IKH = np.eye(15) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T          # Joseph form: stays symmetric
        self.inject(dx)
        return ratio, True

    def inject(self, dx):
        self.q = RL.q_normalize(RL.q_mul(E.rotvec_to_q(dx[0:3]), self.q))
        self.v = self.v + dx[3:6]
        self.p = self.p + dx[6:9]
        self.bg = self.bg + dx[9:12]
        self.ba = self.ba + dx[12:15]

    # ---------------------------------------------------------------- measurement models
    def gnss(self, zp, zv, gate=True):
        """Position and velocity are tested and fused separately, as in EKF3 (VEL_I_GATE,
        POS_I_GATE): a jump in position does not throw away a good velocity."""
        R = RL.q_to_dcm(self.q)
        r = self.c["lever"]
        rw = R @ r
        vw = R @ np.cross(self.last_w, r)
        Hv = np.zeros((3, 15))
        Hv[:, 3:6] = I3
        Hv[:, 0:3] = -E.skew(vw)
        yv = zv - (self.v + vw)
        rv, okv = self.update(yv, Hv, np.eye(3) * self.c["gnss_vel_noise"] ** 2, gate)
        R = RL.q_to_dcm(self.q)                           # after the velocity update
        rw = R @ r
        Hp = np.zeros((3, 15))
        Hp[:, 6:9] = I3
        Hp[:, 0:3] = -E.skew(rw)
        yp = zp - (self.p + rw)
        Rp = np.diag([1.0, 1.0, 4.0]) * self.c["gnss_pos_noise"] ** 2   # height ~2x noisier
        rp, okp = self.update(yp, Hp, Rp, gate)
        return np.r_[yp, yv], (float(np.max(rp)), float(np.max(rv)), okp, okv)

    def baro(self, z, gate=True):
        H = np.zeros((1, 15))
        H[0, 8] = -1.0
        y = np.array([z - (-self.p[2])])
        return y, self.update(y, H, np.array([[self.c["baro_noise"] ** 2]]), gate)

    def heading(self, m, gate=True):
        r, pch, yaw = RL.q_to_euler(self.q)
        z = ATT.mag_heading(m, r, pch)
        H = np.zeros((1, 15))
        eps = 1e-6
        for i in range(3):                                # d(yaw)/d(dtheta), numerically
            dq = np.zeros(3)
            dq[i] = eps
            H[0, i] = E.wrap_pi(RL.q_to_euler(RL.q_mul(E.rotvec_to_q(dq), self.q))[2] - yaw) / eps
        y = np.array([E.wrap_pi(z - yaw)])
        return y, self.update(y, H, np.array([[self.c["hdg_noise"] ** 2]]), gate)


class OutputPredictor:
    """Carries the delayed estimate to the present (EKF2 and EKF3 'output predictor').

    It integrates the bias-corrected IMU at full rate and keeps a short history. Whenever
    the EKF has a new estimate at the horizon, the difference from the history at that
    moment is fed back gently (time constant tau): the output stays smooth, never jumps,
    and follows the EKF."""
    def __init__(self, q, v, p, tau, dt):
        self.q, self.v, self.p = q.copy(), v.copy(), p.copy()
        self.tau, self.dt = tau, dt
        self.hist = deque()
        self.w_corr = np.zeros(3)

    def step(self, t, gyro, acc, bg, ba):
        dt = self.dt
        w = gyro - bg + self.w_corr
        R = RL.q_to_dcm(self.q)
        a = R @ (acc - ba) + E.G_NED
        self.p = self.p + self.v * dt + 0.5 * a * dt * dt
        self.v = self.v + a * dt
        self.q = RL.q_normalize(RL.q_mul(self.q, E.rotvec_to_q(w * dt)))
        self.hist.append([t, self.q.copy(), self.v.copy(), self.p.copy()])

    def correct(self, t_h, ekf, ekf_dt):
        while len(self.hist) > 1 and self.hist[1][0] <= t_h + 1e-9:
            self.hist.popleft()
        if not self.hist:
            return
        _, qo, vo, po = self.hist[0]
        dth = E.q_to_rotvec(RL.q_mul(ekf.q, RL.q_conj(qo)))       # world-frame error
        self.w_corr = (RL.q_to_dcm(self.q).T @ dth) * (0.5 / self.tau)
        gain = ekf_dt / self.tau
        dv, dp = (ekf.v - vo) * gain, (ekf.p - po) * gain
        self.v += dv
        self.p += dp
        for h in self.hist:                                       # move the history too
            h[2] = h[2] + dv
            h[3] = h[3] + dp


def run(L, cfg=None, truth=True):
    """Run the filter over log L (dict of arrays; see flightlog/make_log.py)."""
    c = cfg or Config()
    dt = float(np.median(np.diff(L["imu_t"])))
    n_acc = max(1, int(round(c["ekf_dt"] / dt)))
    D = c["gnss_delay"]
    t_imu = L["imu_t"]
    # --- align on the ground: average 1 s of accel and compass --------------------------
    k1 = int(1.0 / dt)
    a0, m0 = L["acc"][:k1].mean(0), L["mag"][:max(2, int(len(L["mag"]) * 1.0 / t_imu[-1]))].mean(0)
    r0, p0 = ATT.accel_tilt(a0)
    q0 = RL.euler_to_q(r0, p0, ATT.mag_heading(m0, r0, p0))
    if c["init_from_truth"] and "q" in L:
        q0 = L["q"][0]
    pos0 = L["gnss_p"][0] - RL.q_to_dcm(q0) @ c["lever"]
    ekf = ESKF(c, q0, pos0)
    out = OutputPredictor(q0, np.zeros(3), pos0, c["tau_out"], dt)
    # --- measurement queue: (time the filter believes it describes, kind, data) --------
    meas = []
    for tv, ta, zp, zv in zip(L["gnss_t"], L["gnss_arrive"], L["gnss_p"], L["gnss_v"]):
        if not c["use_gnss"]:
            break
        if c["gnss_off"][0] is not None and c["gnss_off"][0] <= tv < c["gnss_off"][1]:
            continue
        zp = zp.copy()
        if c["glitch"] is not None and c["glitch"][0] <= tv < c["glitch"][1]:
            zp += np.asarray(c["glitch"][2])
        t_belief = ta - D                                   # arrival time minus ASSUMED delay
        if c["slip"] is not None and tv >= c["slip"][0]:
            t_belief += c["slip"][1]
        meas.append((t_belief, ta, 0, (zp, zv)))
    if c["use_baro"]:
        meas += [(tb, tb, 1, z) for tb, z in zip(L["baro_t"], L["baro"])]
    if c["use_mag"]:
        meas += [(tm, tm, 2, z) for tm, z in zip(L["mag_t"], L["mag"])]
    meas.sort(key=lambda m: m[0])
    qi = 0
    # --- main loop: one IMU sample at a time --------------------------------------------
    buf = deque()                                    # IMU samples not yet used by the EKF
    rec = {k: [] for k in ("t", "q", "v", "p", "th", "qh", "vh", "ph", "bg", "ba", "sd")}
    innov = {0: [], 1: [], 2: []}
    dang, dvel, nacc = np.zeros(3), np.zeros(3), 0
    for k, t in enumerate(t_imu):
        g, a = L["gyro"][k], L["acc"][k]
        buf.append((t, g, a))
        out.step(t, g, a, ekf.bg, ekf.ba)
        # the EKF horizon: now minus the delay; use the samples that are old enough
        while buf and buf[0][0] <= t - D + 1e-9:
            th, gh, ah = buf.popleft()
            dang += gh * dt
            dvel += ah * dt
            nacc += 1
            if nacc < n_acc:
                continue
            ekf.predict(dang, dvel, nacc * dt)
            dang, dvel, nacc = np.zeros(3), np.zeros(3), 0
            # fuse every measurement whose (believed) time the horizon has reached, as long
            # as it has actually arrived by now
            while qi < len(meas) and meas[qi][0] <= th + 1e-9:
                tb, ta, kind, z = meas[qi]
                if ta > t + 1e-9:
                    break
                qi += 1
                if kind == 0:          # row: t, 3 position and 3 velocity innovations,
                    y, info = ekf.gnss(z[0], z[1], gate=c["gate"] > 0)    # ratios, accepted
                    innov[0].append((th, *y, *info))
                    continue
                if kind == 1:
                    y, (ratio, ok) = ekf.baro(z, gate=c["gate"] > 0)
                else:
                    y, (ratio, ok) = ekf.heading(z, gate=c["gate"] > 0)
                innov[kind].append((th, *y, float(np.max(ratio)), ok))
            out.correct(th, ekf, n_acc * dt)
            rec["th"].append(th), rec["qh"].append(ekf.q.copy())       # 100 Hz
            rec["vh"].append(ekf.v.copy()), rec["ph"].append(ekf.p.copy())
            rec["bg"].append(ekf.bg.copy()), rec["ba"].append(ekf.ba.copy())
            rec["sd"].append(np.sqrt(np.diag(ekf.P)))
        if k % 4 == 0:
            rec["t"].append(t), rec["q"].append(out.q.copy())
            rec["v"].append(out.v.copy()), rec["p"].append(out.p.copy())
    res = {k: np.array(v) for k, v in rec.items()}
    for kind, name in ((0, "gnss"), (1, "baro"), (2, "mag")):
        res["innov_" + name] = np.array(innov[kind], dtype=float) if innov[kind] else np.zeros((0, 3))
    return res


def score(L, r, t_from=6.0, t_to=66.0):
    """Errors of the OUTPUT (present-time) estimate against the truth."""
    idx = np.searchsorted(L["t"], r["t"])
    idx = np.clip(idx, 0, len(L["t"]) - 1)
    sel = (r["t"] >= t_from) & (r["t"] <= t_to)
    te = np.array([E.q_err_deg(qe, L["q"][i]) for qe, i in zip(r["q"], idx)])
    pe = r["p"] - L["p"][idx]
    ve = r["v"] - L["v"][idx]
    g = r["innov_gnss"]
    gnss_ratio = g[:, 7] if len(g) else np.zeros(1)          # position test ratio
    gnss_ok = g[:, 9] if len(g) else np.zeros(1)             # position accepted
    return dict(tilt_rms=E.rms(te[sel, 0]), tilt_max=float(te[sel, 0].max()),
                yaw_rms=E.rms(te[sel, 1]), vel_rms=E.rms(np.linalg.norm(ve[sel, :2], axis=1)),
                vd_rms=E.rms(ve[sel, 2]), pos_rms=E.rms(np.linalg.norm(pe[sel, :2], axis=1)),
                pos_max=float(np.linalg.norm(pe[sel, :2], axis=1).max()),
                hgt_rms=E.rms(pe[sel, 2]),
                gnss_rejected=int(np.sum(gnss_ok == 0)), gnss_fused=int(np.sum(gnss_ok == 1)),
                gnss_vel_rejected=int(np.sum(g[:, 10] == 0)) if len(g) else 0,
                gnss_ratio_max=float(np.max(gnss_ratio)))


SCENARIOS = {
    "nominal": dict(),
    "nodelay": dict(gnss_delay=0.0),
    "slip": dict(slip=(30.0, 0.1)),
    "outage": dict(gnss_off=(30.0, 45.0)),
    "glitch": dict(glitch=(50.0, 55.0, (15.0, 0.0, 0.0))),
    "glitch_nogate": dict(glitch=(50.0, 55.0, (15.0, 0.0, 0.0)), gate=0.0),
}


def sitl():
    """Run the filter on ArduCopter SITL's log (sitl/sitl_log.py) and compare it with
    ArduPilot's own EKF3 (XKF1) against the simulator's truth, at EKF3's log times."""
    S = dict(np.load(E.RESULTS / "sitl_log.npz"))
    ev = json.loads((E.RESULTS / "sitl_events.json").read_text())
    out = {}
    for name, cfg in (("sitl", Config(lever=np.zeros(3), gnss_delay=0.100, gnss_pos_noise=0.3,
                                      gnss_vel_noise=0.1, baro_noise=0.5)),
                      ("sitl_nogate", Config(lever=np.zeros(3), gnss_delay=0.100,
                                             gnss_pos_noise=0.3, gnss_vel_noise=0.1,
                                             baro_noise=0.5, gate=0.0))):
        r = run(S, cfg)
        x = S["xkf1"]
        sim = S["sim"]
        ts = x[:, 0]
        sel = (ts > S["t"][0] + 15) & (ts < S["t"][-1] - 5)
        # truth at the XKF1 times (SIM and SIM2 are logged with XKF1)
        q_t = np.array([np.interp(ts, sim[:, 0], sim[:, j]) for j in range(4, 8)]).T
        p_t = np.array([np.interp(ts, S["sim2"][:, 0], S["sim2"][:, j]) for j in (1, 2, 3)]).T
        v_t = np.array([np.interp(ts, S["sim2"][:, 0], S["sim2"][:, j]) for j in (4, 5, 6)]).T
        q_o = np.array([np.interp(ts, r["t"], r["q"][:, j]) for j in range(4)]).T
        p_o = np.array([np.interp(ts, r["t"], r["p"][:, j]) for j in range(3)]).T
        v_o = np.array([np.interp(ts, r["t"], r["v"][:, j]) for j in range(3)]).T
        q_x = np.array([RL.euler_to_q(*np.radians(e)) for e in x[:, 1:4]])
        res = {}
        for who, qq, pp, vv in (("book", q_o, p_o, v_o), ("ekf3", q_x, x[:, 7:10], x[:, 4:7])):
            te = np.array([E.q_err_deg(a, b) for a, b in zip(qq, q_t)])
            res[who] = dict(tilt_rms=E.rms(te[sel, 0]), yaw_rms=E.rms(te[sel, 1]),
                            vel_rms=E.rms(np.linalg.norm((vv - v_t)[sel, :2], axis=1)),
                            pos_rms=E.rms(np.linalg.norm((pp - p_t)[sel, :2], axis=1)),
                            pos_max=float(np.max(np.linalg.norm((pp - p_t)[sel, :2], axis=1))),
                            hgt_rms=E.rms((pp - p_t)[sel, 2]))
        g = r["innov_gnss"]
        on, off = ev["glitch_on_ms"] / 1000, ev["glitch_off_ms"] / 1000
        res["book"]["gnss_pos_refused"] = int(np.sum(g[:, 9] == 0))
        res["book"]["gnss_vel_refused"] = int(np.sum(g[:, 10] == 0))
        res["book"]["gnss_pos_refused_in_glitch"] = int(np.sum((g[:, 9] == 0) & (g[:, 0] >= on - 0.5)
                                                               & (g[:, 0] <= off + 1.0)))
        res["book"]["ratio_max_glitch"] = float(np.max(g[(g[:, 0] >= on - 0.5) & (g[:, 0] <= off + 1), 7]))
        x4 = S["xkf4"]
        win = (x4[:, 0] >= on - 0.5) & (x4[:, 0] <= off + 1.5)
        res["ekf3"]["SP_max_glitch"] = float(np.max(x4[win, 2]))
        res["ekf3"]["SP_max_else"] = float(np.max(x4[~win & (x4[:, 0] > ts[0] + 15), 2]))
        res["ekf3"]["SV_max_glitch"] = float(np.max(x4[win, 1]))
        res["glitch_s"] = [on, off]
        out[name] = res
        np.savez_compressed(E.RESULTS / f"ekf_{name}.npz", ts=ts, q_o=q_o, p_o=p_o, v_o=v_o,
                            q_t=q_t, p_t=p_t, v_t=v_t, **r)
        print(name, json.dumps(res, indent=None))
    path = E.RESULTS / "ekf.json"
    summary = json.loads(path.read_text()) if path.exists() else {}
    summary.update(out)
    path.write_text(json.dumps(summary, indent=1))


def main():
    if sys.argv[1:] == ["--sitl"]:
        return sitl()
    names = sys.argv[1:] or list(SCENARIOS)
    L = dict(np.load(E.RESULTS / "flightlog.npz"))
    summary = {}
    path = E.RESULTS / "ekf.json"
    if path.exists():
        summary = json.loads(path.read_text())
    for name in names:
        t0 = time.time()
        r = run(L, Config(**SCENARIOS[name]))
        s = score(L, r)
        if name == "nominal":
            s["bg_end_dps"] = np.degrees(r["bg"][-1]).tolist()
            s["ba_end"] = r["ba"][-1].tolist()
            s["sd_end"] = r["sd"][-1].tolist()
        summary[name] = s
        np.savez_compressed(E.RESULTS / f"ekf_{name}.npz", **r)
        print(f"{name:14s} tilt {s['tilt_rms']:.2f} (max {s['tilt_max']:.2f}) yaw {s['yaw_rms']:.2f} deg |"
              f" vel {s['vel_rms']:.3f} m/s | pos {s['pos_rms']:.2f} (max {s['pos_max']:.2f}) hgt "
              f"{s['hgt_rms']:.2f} m | GNSS fused {s['gnss_fused']} refused {s['gnss_rejected']}"
              f" ({time.time() - t0:.0f} s)")
    path.write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
