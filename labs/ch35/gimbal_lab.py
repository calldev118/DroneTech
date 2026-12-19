"""Lab 35.3: how well must the gimbal hold the camera, and how well can it?

RD-2 flies a survey line at 5 m/s across a 6 m/s wind from the north with gusts, in
Chapter 20's simulator (RK4 at 500 Hz) with Chapter 31's corrected Dryden gusts
(labs/ch31/dryden.py). Its roll and pitch, plus 0.10 deg of 83 Hz vibration from the
rotors (ASSUMED, as in Lab 35.1), are what the camera mount must cancel.

One gimbal axis is modelled as a rigid camera of inertia J on a bearing, pulled towards
the frame by its cable and friction (k_c, b_c), on a base isolated by four rubber balls
(12 Hz, R50). Four mounts are compared on the pitch and roll axes:
    fixed       the camera bolted to the isolated plate: it tilts with RD-2;
    servo       a hobby servo turns the camera by the flight controller's attitude,
                sent at 50 Hz, 20 ms late, through a 30 ms servo (ASSUMED values);
    brushless   a direct-drive motor closes a 1 kHz loop on the camera's own IMU
                (crossover about 15 Hz), torque limited to 0.08 N m (ASSUMED);
    unbalanced  the same with the camera's centre of mass 3 mm off the pitch axis.
For each: the pointing error, the angular rate (which smears a picture during its
exposure: 2 ms for the visible camera under cloud, the bolometer's 10 ms for the
thermal one), the ground error from 25 m, and the motor torque used. The yaw axis shows
what a two-axis gimbal (R2's original choice) would let through.

All gimbal numbers are ASSUMED typical values (no maker publishes them for the ZT6).
Writes results/gimbal.json and results/gimbal.npz (Figure 35.7).
Run: tools/sitl/venv/bin/python labs/ch35/gimbal_lab.py   (about 40 s)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in ("labs/ch20", "labs/ch04/rotations", "labs/ch31"):
    sys.path.insert(0, str(ROOT / p))
import payload as P                                  # noqa: E402
import dryden                                        # noqa: E402  Chapter 31's corrected gusts
from quadsim import model as MD, ctrl as C, sim as S  # noqa: E402

OUT = HERE / "results"
T_FLY, T_SKIP, DT_Q = 40.0, 10.0, 0.002
J = 2.0e-4            # kg m^2, camera + bracket about one axis (ASSUMED)
K_C, B_C = 0.02, 0.002   # N m/rad and N m s/rad: cable spring and friction (ASSUMED)
TAU_MAX = 0.08        # N m (ASSUMED)
F_ISO, Z_ISO = 12.0, 0.10
F_VIB, A_VIB = 83.4, math.radians(0.10)
M_CAM, D_IMB = 0.12, 0.003   # kg on the pitch axis and its offset, m (ASSUMED)
DT_G = 0.0005         # gimbal integration step, s
FPX_TH = P.TH_F / P.TH_PITCH       # 1,083 px per rad
FPX_VIS = P.VIS_FPX                # 2,113 px per rad
T_EXP_VIS, T_EXP_TH = 0.002, P.TH_TAU


def fly():
    Pm = MD.Params()
    wind = dryden.Wind(6.0, from_deg=0.0, gusts=True, t_end=T_FLY + 1, seed=35)
    sim = S.Sim(Pm, MD.state0([0.0, -60.0, -25.0], Pm.n), dt=DT_Q, wind=wind)

    def sp(t):
        return {"pos": [0.0, -60.0 + P.RD2_SURVEY_V * max(t - 3.0, 0.0), -25.0],
                "yaw": math.radians(90.0)}
    log = sim.run(T_FLY, C.Cascade(Pm), sp)
    k = log["t"] >= T_SKIP
    return (log["t"][k] - T_SKIP, log["euler"][k], log["w"][k], log["acc"][k], log["v"][k])


def isolate(t, x, fn=F_ISO, z=Z_ISO):
    """The plate on its rubber balls: a 2nd-order low-pass from the frame's angle."""
    wn = 2 * math.pi * fn
    y, yd = x[0], 0.0
    out = np.empty_like(x)
    dt = t[1] - t[0]
    xd = np.gradient(x, dt)
    for i in range(len(x)):
        ydd = wn * wn * (x[i] - y) + 2 * z * wn * (xd[i] - yd)
        yd += ydd * dt
        y += yd * dt
        out[i] = y
    return out


def axis(t, base, case, acc_x=None):
    """Camera angle on one axis (rad) for a given base angle; returns angle, rate, torque."""
    n = len(t)
    th, om, integ, tau = 0.0, 0.0, 0.0, 0.0
    out_th, out_om, out_tau = np.empty(n), np.empty(n), np.empty(n)
    wb = np.gradient(base, t[1] - t[0])
    wn = 2 * math.pi * 15.0
    kp, kd, ki = J * wn * wn, 2 * 0.7 * wn * J, J * wn * wn * wn / 10
    servo_pos, last_cmd, next_cmd_t, queue = 0.0, 0.0, 0.0, []
    next_ctrl = 0.0
    for i in range(n):
        if case == "fixed":
            th, om = base[i], wb[i]
        elif case == "servo":
            if t[i] >= next_cmd_t:                       # 50 Hz attitude, 20 ms late
                queue.append((t[i] + 0.020, -base[i]))
                next_cmd_t += 0.020
            while queue and queue[0][0] <= t[i]:
                last_cmd = queue.pop(0)[1]
            servo_pos += (last_cmd - servo_pos) * min(1.0, DT_G / 0.030)
            th_new = base[i] + servo_pos
            om = (th_new - th) / DT_G if i else 0.0
            th = th_new
        else:
            if t[i] >= next_ctrl:                        # 1 kHz loop on the camera IMU
                integ += -th * 1e-3
                tau = float(np.clip(-kp * th - kd * om + ki * integ, -TAU_MAX, TAU_MAX))
                next_ctrl += 1e-3
            imb = 0.0
            if case == "unbalanced":
                # worst case: the heavy side hangs the same way the cable pulls
                imb = -M_CAM * D_IMB * (P.G * math.cos(th) + abs(acc_x[i]))
            acc = (tau + K_C * (base[i] - th) + B_C * (wb[i] - om) + imb) / J
            om += acc * DT_G
            th += om * DT_G
        out_th[i], out_om[i], out_tau[i] = th, om, tau
    return out_th, out_om, out_tau


def stats(t, th, om, skip=2.0):
    k = t >= skip                                        # leave out the start-up transient
    th, om = th[k], om[k]
    e = np.degrees(th)
    return dict(mean_deg=round(float(e.mean()), 3),
                rms_deg=round(float(np.sqrt(np.mean(e ** 2))), 4),
                max_deg=round(float(np.max(np.abs(e))), 4),
                rate_rms_dps=round(float(np.degrees(np.sqrt(np.mean(om ** 2)))), 3),
                blur_vis_px=round(float(np.sqrt(np.mean(om ** 2)) * T_EXP_VIS * FPX_VIS), 3),
                blur_th_px=round(float(np.sqrt(np.mean(om ** 2)) * T_EXP_TH * FPX_TH), 3),
                ground_rms_m=round(float(25.0 * np.tan(np.sqrt(np.mean(th ** 2)))), 3))


def main():
    t, eul, w, acc, v = fly()
    tg = np.arange(0, t[-1], DT_G)
    res = dict(flight=dict(speed=round(float(np.hypot(v[:, 0], v[:, 1]).mean()), 2),
                           roll_mean=round(float(np.degrees(eul[:, 0].mean())), 2),
                           roll_std=round(float(np.degrees(eul[:, 0].std())), 3),
                           pitch_mean=round(float(np.degrees(eul[:, 1].mean())), 2),
                           pitch_std=round(float(np.degrees(eul[:, 1].std())), 3),
                           yaw_std=round(float(np.degrees(eul[:, 2].std())), 3),
                           rate_std_dps=[round(float(x), 2) for x in np.degrees(w.std(axis=0))]))
    print(res["flight"])
    npz = dict(t=tg[::20])
    vib = A_VIB * np.sin(2 * math.pi * F_VIB * tg)
    for ax, j in (("roll", 0), ("pitch", 1)):
        frame = np.interp(tg, t, eul[:, j]) + vib     # the steady lean included
        base = isolate(tg, frame)
        ax_acc = np.interp(tg, t, acc[:, 0]) if ax == "pitch" else None
        res[ax] = {}
        cases = ("fixed", "servo", "brushless") + (("unbalanced",) if ax == "pitch" else ())
        for case in cases:
            th, om, tau = axis(tg, base, case, ax_acc)
            st = stats(tg, th, om)
            if case in ("brushless", "unbalanced"):
                st["torque_rms_mNm"] = round(float(np.sqrt(np.mean(tau ** 2)) * 1e3), 2)
                st["torque_max_mNm"] = round(float(np.max(np.abs(tau)) * 1e3), 2)
            res[ax][case] = st
            npz[f"{ax}_{case}"] = np.degrees(th[::20])
            print(ax, case, st)
        npz[f"{ax}_frame"] = np.degrees(frame[::20])
    yaw_dev = np.unwrap(eul[:, 2]) - np.unwrap(eul[:, 2]).mean()
    res["yaw_two_axis"] = dict(yaw_std_deg=round(float(np.degrees(yaw_dev.std())), 3),
                               edge_px_vis=round(float(yaw_dev.std() * P.VIS_W / 2), 1),
                               rate_rms_dps=round(float(np.degrees(w[:, 2].std())), 3),
                               blur_edge_px_th=round(float(w[:, 2].std() * T_EXP_TH * P.TH_W / 2), 3))
    res["assumed"] = dict(J=J, k_c=K_C, b_c=B_C, tau_max=TAU_MAX, crossover_hz=15.0,
                          servo_delay_s=0.020, servo_tau_s=0.030, imbalance_mm=D_IMB * 1e3,
                          cam_mass=M_CAM, vib_deg=0.10, vib_hz=F_VIB)
    res["imbalance_static_mNm"] = round(M_CAM * D_IMB * P.G * 1e3, 2)
    OUT.mkdir(exist_ok=True)
    (OUT / "gimbal.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "gimbal.npz", **npz)


if __name__ == "__main__":
    main()
