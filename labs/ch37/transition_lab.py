"""Lab 37.3: the transition, worked out from the forces, frame by frame.

Run:  tools/venv/bin/python labs/ch37/transition_lab.py      (about 2 s)

1. Forward transition of RD-3Q, level at 30 m, as ArduPlane does it (Section 37.3): the
   cruise motor at full power, the body held level, the lift motors holding the height until
   the airspeed reaches AIRSPEED_MIN (14 m/s); then their throttle falls to zero over
   Q_TRANSITION_MS (5 s) and the wing, pitching up a little, takes over. Every 0.01 s:
   speed, wing lift, rotor lift, angle of attack, and the power of both systems. The lift
   rotors' induced velocity in forward flight follows momentum theory (Glauert), so the
   "translational lift" that lowers their power as speed builds is included.
2. Back-transition: from 16 m/s with the cruise motor off, by drag alone, and at
   ArduPlane's Q_TRANS_DECEL of 2 m/s^2.
3. The transition corridor of a tilt-rotor version: for each airspeed, the nacelle angles at
   which it can hold its height with the wing between -4 deg and its stall and the rotors
   within their full thrust (T/W 2), slowing by no more than 2 m/s^2; and the narrow band
   in which it flies steady and level.
Writes results/transition.json and results/transition.npz (Worked examples 37.10 to
37.12, Figures 37.10 and 37.11).
"""
import json
import math
from pathlib import Path

import numpy as np

import rd3q as Q

rd3 = Q.rd3
HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO = Q.G, Q.RHO0
P3 = json.loads((Q.ROOT / "labs/ch36/results/aero.json").read_text())["part3"]
CLA, CL0 = P3["cla"], P3["cl0"]                       # whole aircraft (Lab 36.2)
I_WING = math.radians(2.0)                            # wing rigged to the pod (Ch 36)
K = rd3.F.RD3_K
SZ = json.loads((HERE / "results/sizing.json").read_text())
M = Q.mass()
W = M * G
T_HOVER = W / 4
VH = math.sqrt(T_HOVER / (2 * RHO * math.pi * Q.R_LIFT ** 2))
P_SHAFT_H = SZ["lift"]["hover"]["p_shaft"]           # 89.4 W per rotor (Lab 37.2)
ETA_LIFT = SZ["lift"]["hover"]["eff_chain"]          # pack to shaft, 0.79
KAPPA = 1.15                                          # induced power factor (ASSUMED)
P0 = P_SHAFT_H - KAPPA * T_HOVER * VH                 # profile power per rotor
V_MIN, T_TRANS, V_CRUISE = 14.0, 5.0, 16.0           # AIRSPEED_MIN, Q_TRANSITION_MS


def cruise_thrust(v):
    """RD-3's cruise propeller (Ch 36): 17.3 N static, 10.3 N at 16 m/s, about linear."""
    return 17.3 + (10.3 - 17.3) * v / 16.0


def induced(t, v):
    """Glauert: vi = vh'^2 / sqrt(V^2 + vi^2), with vh' for this thrust (edgewise flow)."""
    if t <= 0:
        return 0.0
    vh2 = t / (2 * RHO * math.pi * Q.R_LIFT ** 2)
    vi = math.sqrt(vh2)
    for _ in range(60):
        vi = vh2 / math.sqrt(v * v + vi * vi)
    return vi


def lift_power(t_total, v):
    """Electrical power of the four lift motors carrying t_total (N) at airspeed v."""
    if t_total <= 0:
        return 0.0
    t = t_total / 4
    return 4 * (KAPPA * t * induced(t, v) + P0) / ETA_LIFT


def forward_transition(dt=0.01, theta_max=math.radians(3.0)):
    v, x, t = 0.0, 0.0, 0.0
    phase, t_ramp, rows = 1, None, []
    while t < 30.0:
        q = 0.5 * RHO * v * v
        if phase == 1:
            theta = 0.0
            cl = CL0 + CLA * (theta + I_WING)
            lift = q * rd3.S * cl
            t_lift = max(W - lift, 0.0)
            if v >= V_MIN:
                phase, t_ramp, t_lift0 = 2, t, t_lift
        if phase == 2:
            frac = max(1 - (t - t_ramp) / T_TRANS, 0.0)
            t_lift = t_lift0 * frac
            cl = (W - t_lift) / max(q * rd3.S, 1e-6)          # the wing takes the rest
            theta = (cl - CL0) / CLA - I_WING
            lift = q * rd3.S * cl
        alpha = theta + I_WING
        drag = q * rd3.S * (Q.CD0_Q + K * cl * cl)
        thrust = cruise_thrust(v) if v < V_CRUISE or phase == 1 else drag
        p_fw = 266.0 if thrust > drag + 0.01 else drag * v / (rd3.F.RD3_ETA_P * rd3.F.RD3_ETA_ME)
        p_lift = lift_power(t_lift, v)
        rows.append((t, x, v, lift, t_lift, math.degrees(alpha), cl, drag, thrust, p_lift, p_fw))
        acc = (thrust - drag) / M
        v += acc * dt
        x += v * dt
        t += dt
        if phase == 2 and t - t_ramp > T_TRANS + 3:
            break
    a = np.array(rows)
    cols = ("t", "x", "v", "wing", "rotor", "alpha", "cl", "drag", "thrust", "p_lift", "p_fw")
    T = {c: a[:, i] for i, c in enumerate(cols)}
    i1 = int(np.argmax(T["v"] >= V_MIN))
    i2 = int(np.argmax(T["rotor"] <= 0.0)) if (T["rotor"] <= 0).any() else len(a) - 1
    p_tot = T["p_lift"] + T["p_fw"]
    e = float(np.trapezoid(p_tot[: i2 + 1], T["t"][: i2 + 1]) / 3600)
    frames = [round(float(x), 1) for x in np.interp([0, 3, 6, T["t"][i1], T["t"][i1] + 2.5,
                                                     T["t"][i2]], T["t"], T["x"])]
    return dict(t_to_vmin=round(float(T["t"][i1]), 2), x_to_vmin=round(float(T["x"][i1]), 1),
                t_done=round(float(T["t"][i2]), 2), x_done=round(float(T["x"][i2]), 1),
                v_done=round(float(T["v"][i2]), 2), alpha_done=round(float(T["alpha"][i2]), 2),
                p_hover=round(float(p_tot[0]), 0), p_peak=round(float(p_tot.max()), 0),
                t_peak=round(float(T["t"][np.argmax(p_tot)]), 2),
                p_lift_at_vmin=round(float(T["p_lift"][i1]), 0),
                lift_share_at_vmin=round(float(T["wing"][i1] / W), 3),
                energy_wh=round(e, 2), vh=round(VH, 2), p0=round(P0, 1),
                frames_x=frames), T


def back_transition(v0=V_CRUISE):
    """Stopping from cruise: drag only (body level, lift motors take over the weight as the
    wing unloads) against ArduPlane's commanded 2 m/s^2."""
    v, x, t, dt = v0, 0.0, 0.0, 0.01
    marks = {}
    while v > 3.0:
        q = 0.5 * RHO * v * v
        cl = min(CL0 + CLA * I_WING, W / (q * rd3.S))
        d = q * rd3.S * (Q.CD0_Q + K * cl * cl)
        v -= d / M * dt
        x += v * dt
        t += dt
        for target in (8.0, 3.0):
            if v <= target and target not in marks:
                marks[target] = dict(t=round(t, 1), x=round(x, 0))
    a = 2.0
    return dict(drag_only_to_8=marks[8.0], drag_only_to_3=marks[3.0],
                decel_2=dict(t=round(v0 / a, 1), x=round(v0 * v0 / (2 * a), 0)),
                decel_at_16=round(0.5 * RHO * v0 ** 2 * rd3.S * (Q.CD0_Q + K * 0.4 ** 2) / M, 2))


def corridor(t_max_ratio=2.0, alpha_min=math.radians(-4.0), a_dec=2.0):
    """Tilt-rotor, nacelle tilt tau from vertical (0) to forward (90 deg), height held:
    T cos(tau) + L(alpha) = W with alpha between -4 deg and the stall and 0 <= T <= T_max.
    Outer corridor: the speed may change, but not fall faster than a_dec (ArduPilot's
    Q_TRANS_DECEL). Inner band: steady level flight, T sin(tau) = D exactly."""
    alpha_stall = (rd3.CLMAX - CL0) / CLA
    t_max = t_max_ratio * W
    vs = np.arange(0.0, 26.01, 0.5)
    taus = np.radians(np.arange(0.0, 90.01, 0.5))
    al = np.linspace(alpha_min, alpha_stall, 1201)
    cl = CL0 + CLA * al
    outer, inner = [], []
    for v in vs:
        q = 0.5 * RHO * v * v
        lift, drag = q * rd3.S * cl, q * rd3.S * (Q.CD0_Q + K * cl * cl)
        need = W - lift
        ok_o, ok_i = [], []
        for tau in taus:
            c, s_ = math.cos(tau), math.sin(tau)
            if c > 1e-9:
                thrust = np.where(need >= 0, need / c, np.inf)
                acc = (np.minimum(thrust, 1e9) * s_ - drag) / M
                good = (thrust <= t_max) & (acc >= -a_dec)
                f = need * s_ - drag * c                       # zero: steady level
                idx = np.where(np.sign(f[:-1]) != np.sign(f[1:]))[0]
                steady = any(need[i] >= 0 and math.hypot(need[i], drag[i]) <= t_max
                             for i in idx) or (v == 0 and tau == 0)
            else:                                              # nacelles fully forward
                spans = lift.min() <= W <= lift.max()
                good = np.array([spans and drag.min() <= t_max])
                steady = bool(good[0])
            ok_o.append(bool(good.any()))
            ok_i.append(bool(steady))
        for lst, ok in ((outer, ok_o), (inner, ok_i)):
            ok = np.array(ok)
            lst.append((float(np.degrees(taus[ok].min())) if ok.any() else np.nan,
                        float(np.degrees(taus[ok].max())) if ok.any() else np.nan))
    return vs, np.array(outer), np.array(inner), math.degrees(alpha_stall)


def main():
    OUT.mkdir(exist_ok=True)
    fw, T = forward_transition()
    bk = back_transition()
    vs, band, inner, a_st = corridor()
    full_fwd = vs[np.where(band[:, 1] >= 89.9)[0]]
    res = dict(mass=round(M, 3), forward=fw, back=bk,
               corridor=dict(alpha_stall_body_deg=round(a_st, 2),
                             v_first_fully_forward=float(full_fwd.min()) if len(full_fwd) else None,
                             band_at={f"{v:.0f}": [round(b, 1) for b in band[i]]
                                      for i, v in enumerate(vs) if v in (0, 4, 8, 10, 12, 14, 16)},
                             steady_at={f"{v:.0f}": [round(b, 1) for b in inner[i]]
                                        for i, v in enumerate(vs) if v in (4, 8, 10, 12, 16, 20)}))
    (OUT / "transition.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "transition.npz", vs=vs, band=band, inner=inner, **T)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
