"""Lab 29.4: jamming, spoofing and losing GNSS, on paper and in a small simulation.

    tools/venv/bin/python labs/ch29/threats_lab.py          # a few seconds

1. Jamming: how close a jammer of a given power has to be to push the GPS L1 C/A
   carrier-to-noise density below a tracking threshold (free space, line of sight).
   The measured C/N0 at IISC (Lab 29.2's data) shows the starting point.
2. Spoofing (and a sweep of drag speeds): a hovering drone whose position comes from a Kalman filter (IMU + GNSS)
   with an EKF3-like innovation gate (5 sigma; reset to GNSS after 10 s of rejection,
   ArduPilot AP_NavEKF3). Three attacks: a 50 m jump, a 0.3 m/s drag-off, a jump of
   50 m together with a second, honest receiver that votes.
3. GNSS lost: dead reckoning on the IMU alone.
Every number marked ASSUMED below is a typical value, not a measurement.
Writes results/threats.json and results/threats_series.npz.
"""
import json
from pathlib import Path

import numpy as np

import gnss
import rtklib

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# ---- the signal (IS-GPS-200: minimum received L1 C/A power at the antenna)
P_MIN_DBM = -128.5               # -158.5 dBW
K_DBM = -174.0                   # thermal noise density at 290 K, dBm/Hz
NF_DB = 2.0                      # receiver noise figure, ASSUMED
LAMBDA = gnss.C / gnss.F_L1      # 0.1903 m
THRESH = {"acquire": 35.0, "track": 28.0}   # dB-Hz, ASSUMED typical receiver
JAM_BW = 10e6                    # jammer noise bandwidth, Hz, ASSUMED (covers C/A)
ANT_GAIN = {"zenith-pointing patch, jammer at horizon": -5.0,
            "isotropic": 0.0}    # dBi toward the jammer, ASSUMED


def fspl_db(d):
    return 20 * np.log10(4 * np.pi * d / LAMBDA)


def cn0_with_jammer(c_dbm, j_dbm):
    """C/N0 (dB-Hz) when a noise jammer of power j_dbm at the antenna output spreads
    over JAM_BW: the jammer adds J/B to the noise density."""
    n0 = 10 ** ((K_DBM + NF_DB) / 10)
    j0 = 10 ** (j_dbm / 10) / JAM_BW
    return c_dbm - 10 * np.log10(n0 + j0)


def jam_range(p_jam_dbm, gain_db, threshold, c_dbm=P_MIN_DBM):
    """Distance (m) inside which the jammer pushes C/N0 below `threshold`."""
    j0_need = 10 ** ((c_dbm - threshold) / 10) - 10 ** ((K_DBM + NF_DB) / 10)
    j_need = 10 * np.log10(j0_need * JAM_BW)          # dBm at the antenna output
    return 10 ** ((p_jam_dbm + gain_db - j_need - fspl_db(1.0)) / 20)


def measured_cn0():
    """GPS L1 C/A C/N0 at IISC through the day, against elevation (every 5 min)."""
    ref = np.array(json.loads((RES / "references.json").read_text())["IISC00IND"]["xyz"])
    nav, _, _ = gnss.read_nav(rtklib.NAV, "G")
    els, cn0 = [], []
    for t, o in gnss.read_obs(rtklib.obs("IISC00IND"), every=300, systems="G"):
        for p, (pr, s) in o.items():
            e = gnss.select(nav.get(p, []), t)
            if e is None or s <= 0:
                continue
            el = gnss.az_el(ref, gnss.sat_pos(e, t - pr / gnss.C, "G")[0])[1]
            if el > 0:
                els.append(np.degrees(el))
                cn0.append(s)
    return np.array(els), np.array(cn0)


# ---- the filter: 1-D (north), position / velocity / accelerometer bias
DT, T_END = 0.01, 240.0
GNSS_DT, GNSS_SIGMA = 0.2, 1.0          # 5 Hz, 1.0 m per axis, ASSUMED (Lab 29.2: ~1.3)
ACC_VRW = 70e-6 * 9.81                  # 70 ug/sqrt(Hz) (Lab 18.1), in m/s^2/sqrt(Hz)
ACC_BIAS = 0.02                         # true residual bias, m/s^2 (2 mg), ASSUMED
GATE = 5.0                              # EK3_POS_I_GATE 500 -> 5 sigma
RETRY = 10.0                            # posRetryTimeUseVel_ms = 10000


def simulate(attack, seed=1, honest_second=False, drag_speed=0.3):
    """Closed loop: a position controller holds the *estimated* position at 0, so a
    fooled filter moves the real drone. Returns arrays and events."""
    rng = np.random.default_rng(seed)
    n = int(T_END / DT)
    x_true = v_true = 0.0
    xh = np.zeros(3)                                    # pos, vel, bias estimate
    p = np.diag([1.0, 0.1, 0.05 ** 2])
    q_acc = ACC_VRW ** 2 / DT                           # white accel noise variance
    log = np.zeros((n, 4))
    last_pass, rejected, resets = 0.0, 0, 0
    for k in range(n):
        t = k * DT
        a_cmd = -1.0 * xh[0] - 1.8 * xh[1]              # hold estimated position at 0
        a_cmd = float(np.clip(a_cmd, -3, 3))
        v_true += a_cmd * DT
        x_true += v_true * DT
        a_meas = a_cmd + ACC_BIAS + rng.normal(0, np.sqrt(q_acc))
        f = np.array([[1, DT, -0.5 * DT * DT], [0, 1, -DT], [0, 0, 1]])
        xh = f @ xh + np.array([0.5 * DT * DT, DT, 0]) * a_meas
        g = np.array([0.5 * DT * DT, DT, 0])
        p = f @ p @ f.T + np.outer(g, g) * q_acc + np.diag([0, 0, (1e-4) ** 2 * DT])
        if attack == "lost" and t >= 60:                # GNSS gone (jammed)
            log[k] = (t, x_true, xh[0], 0)
            continue
        if k % int(GNSS_DT / DT):
            log[k] = (t, x_true, xh[0], log[k - 1, 3] if k else 0)
            continue
        z = x_true + rng.normal(0, GNSS_SIGMA)
        if attack == "jump" and t >= 60:
            z += 50.0
        if attack == "drag" and t >= 60:
            z += drag_speed * (t - 60)
        if honest_second and t >= 60:                   # second receiver disagrees
            z2 = x_true + rng.normal(0, GNSS_SIGMA)
            if abs(z - z2) > GATE * np.sqrt(2) * GNSS_SIGMA:
                log[k] = (t, x_true, xh[0], 2)          # vote: skip both
                last_pass = t
                continue
        h = np.array([1.0, 0, 0])
        s = h @ p @ h + GNSS_SIGMA ** 2
        nu = z - xh[0]
        flag = 0
        if nu * nu / (GATE ** 2 * s) < 1:               # EKF3's test ratio < 1
            kg = p @ h / s
            xh = xh + kg * nu
            p = (np.eye(3) - np.outer(kg, h)) @ p
            last_pass = t
        elif t - last_pass > RETRY:                     # posTimeout: reset to GNSS
            xh[0] = z
            p[0, 0] = GNSS_SIGMA ** 2
            last_pass, resets, flag = t, resets + 1, 3
        else:
            rejected += 1
            flag = 1
        log[k] = (t, x_true, xh[0], flag)
    return log, dict(rejected=rejected, resets=resets)


def summary(log, t0=60.0):
    t, xt, xe = log[:, 0], log[:, 1], log[:, 2]
    m = t >= t0
    return dict(true_offset_end=float(xt[-1]), est_offset_end=float(xe[-1]),
                true_max=float(np.abs(xt[m]).max()),
                first_reset_s=float(t[(log[:, 3] == 3)][0] - t0) if (log[:, 3] == 3).any()
                else None)


def main():
    RES.mkdir(exist_ok=True)
    out = {"assumed": dict(noise_figure_db=NF_DB, thresholds=THRESH, jam_bw_hz=JAM_BW,
                           gnss_sigma_m=GNSS_SIGMA, acc_bias=ACC_BIAS)}
    c_n0 = P_MIN_DBM - (K_DBM + NF_DB)
    out["cn0_min_signal"] = round(c_n0, 2)
    out["noise_in_2mhz_dbm"] = round(K_DBM + NF_DB + 10 * np.log10(2.046e6), 2)
    els, cn0 = measured_cn0()
    out["measured_cn0"] = dict(n=int(len(cn0)), median=float(np.median(cn0)),
                               above_60deg=float(np.median(cn0[els > 60])),
                               below_15deg=float(np.median(cn0[els < 15])))
    rows = []
    for p_w in (0.01, 0.1, 1.0, 10.0):
        for gname, gdb in ANT_GAIN.items():
            r = {k: jam_range(10 * np.log10(p_w * 1000), gdb, v) for k, v in THRESH.items()}
            rows.append(dict(power_w=p_w, antenna=gname, acquire_m=round(float(r["acquire"])),
                             track_m=round(float(r["track"]))))
    out["jam"] = rows
    print(f"C/N0 of the minimum signal {c_n0:.1f} dB-Hz; measured median "
          f"{out['measured_cn0']['median']:.1f}")
    for r in rows:
        print(f"  {r['power_w']:6.2f} W, {r['antenna']:42s}: lose tracking inside "
              f"{r['track_m']:>7,} m, no new fix inside {r['acquire_m']:>7,} m")

    ser = {"cn0_el": np.c_[els, cn0]}
    out["attacks"] = {}
    for name, kw in (("jump", {}), ("drag", {}), ("jump_two_receivers", dict(honest_second=True)),
                     ("lost", {})):
        log, ev = simulate(name.split("_")[0], **kw)
        s = summary(log)
        s.update(ev)
        out["attacks"][name] = s
        ser[name] = log[::10].astype(np.float32)
        print(f"  {name:20s}: real drone ends {s['true_offset_end']:+7.1f} m, "
              f"estimate {s['est_offset_end']:+7.1f} m, rejected {ev['rejected']}, "
              f"resets {ev['resets']} (first {s['first_reset_s']})")
    # how fast can a drag be before the gate notices? (starts at once, no ramp)
    out["drag_sweep"] = []
    for u in (0.3, 1.0, 3.0, 10.0, 30.0):
        log, ev = simulate("drag", drag_speed=u)
        out["drag_sweep"].append(dict(speed=u, rejected=ev["rejected"], resets=ev["resets"],
                                      true_offset_end=round(float(log[-1, 1]), 1)))
    print("  drag sweep:", out["drag_sweep"])
    (RES / "threats.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "threats_series.npz", **ser)


if __name__ == "__main__":
    main()
