"""Lab 36.6: launching and recovering RD-3 (3.19 kg, stall 9.2 m/s).

    tools/sitl/venv/bin/python labs/ch36/launch_lab.py     # a few seconds

1. Hand launch: a two-dimensional flight model (lift, drag, thrust that falls with speed,
   pitch held at 10 deg, the motor starting 0.3 s after a level throw from 1.8 m, as
   TKOFF_THR_DELAY 3 asks). How fast must the throw be so that RD-3 never sinks below
   1 m and never passes its stall angle?
2. Launchers: the speed at the end of the rail and the peak acceleration (g on the camera)
   for a bungee on a 3 m and a 5 m rail and for a constant-force (pneumatic) catapult.
3. Recovery: belly landing (slide on grass), parachute (canopy size, drift, impact),
   and arresting a hook on a line (Zipline's way): distances and g.
Writes results/launch.json and results/launch.npz (Figure 36.15).
"""
import json
import math
from pathlib import Path

import numpy as np

import rd3

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
G, RHO = rd3.G, 1.225
M = rd3.mass()
W = M * G
I_WING = math.radians(2.0)                  # wing rigged to the pod (Lab 36.2)
AERO = json.loads((OUT / "aero.json").read_text())["part3"]
CL0, CLA = AERO["cl0"] + AERO["cla"] * I_WING, AERO["cla"]     # per pod angle
A_STALL = (rd3.CLMAX - CL0) / CLA           # pod angle of attack at CL max


def thrust(v):
    """RD-3's 12 x 8 at full power: 17.3 N static, 10.3 N at 16 m/s (Ch 7), linear."""
    return max(17.3 - (17.3 - 10.3) * v / 16.0, 0.0)


def coeffs(alpha):
    if alpha <= A_STALL:
        cl = CL0 + CLA * alpha
        cd = rd3.CD0 + rd3.F.RD3_K * cl * cl
    else:                                    # past the stall: lift falls, drag climbs
        cl = rd3.CLMAX - 2.0 * (alpha - A_STALL)
        cd = rd3.CD0 + rd3.F.RD3_K * rd3.CLMAX ** 2 + 1.5 * (alpha - A_STALL)
    return cl, cd


def fly(v0, gamma0_deg=0.0, theta_deg=10.0, z0=1.8, delay=0.3, t_end=6.0, dt=0.002):
    """Point mass in the vertical plane with the pitch angle held by the autopilot
    (first-order, 0.25 s) and the motor off for `delay` seconds."""
    x, z, v, gam = 0.0, z0, v0, math.radians(gamma0_deg)
    theta = math.radians(gamma0_deg + 2.0)
    th_cmd = math.radians(theta_deg)
    out = []
    t = 0.0
    while t < t_end:
        alpha = theta - gam
        cl, cd = coeffs(alpha)
        q = 0.5 * RHO * v * v * rd3.S
        T = thrust(v) if t >= delay else 0.0
        dv = (T * math.cos(alpha) - q * cd) / M - G * math.sin(gam)
        dgam = (q * cl + T * math.sin(alpha) - W * math.cos(gam)) / (M * v)
        theta += (th_cmd - theta) / 0.25 * dt
        v += dv * dt
        gam += dgam * dt
        x += v * math.cos(gam) * dt
        z += v * math.sin(gam) * dt
        out.append((t, x, z, v, math.degrees(alpha)))
        t += dt
        if z <= 0.0:
            break
    return np.array(out)


def hand_launch():
    res, tracks = {}, {}
    for v0 in (8.0, 9.0, 10.0, 11.0, 12.0, 13.0):
        a = fly(v0)
        crashed = a[-1, 2] <= 0.0
        res[f"{v0:.0f}"] = dict(z_min=round(float(a[:, 2].min()), 2),
                                v_min=round(float(a[:, 3].min()), 2),
                                alpha_max=round(float(a[:, 4].max()), 1),
                                crashed=bool(crashed),
                                z_3s=round(float(np.interp(3.0, a[:, 0], a[:, 2])), 1))
        tracks[v0] = a
    # a good throw: never below 1 m and never past the stall angle
    need = next((float(k) for k, r in res.items() if r["z_min"] >= 1.0 and not r["crashed"]
                 and r["alpha_max"] < math.degrees(A_STALL)), None)
    return res, need, tracks


def launcher(kind, rail, v_out=14.0, pre=0.5):
    """Acceleration along a rail of length `rail` (m) that delivers v_out at its end.
    bungee: force falls linearly with travel from F0 to pre x F0 (pre-stretched rubber);
    catapult: constant force. Drag and the motor are small here and left out."""
    if kind == "catapult":
        a = v_out ** 2 / (2 * rail)
        return dict(a_peak_g=round(a / G + math.sin(math.radians(10)), 2),
                    a_mean_g=round(a / G, 2), time_s=round(v_out / a, 3))
    # work = integral of F ds = F0 rail (1 + pre) / 2 = m v^2 / 2 (+ climbing the 10 deg rail)
    work = 0.5 * M * v_out ** 2 + W * rail * math.sin(math.radians(10))
    f0 = 2 * work / (rail * (1 + pre))
    s = np.linspace(0, rail, 2001)
    f = f0 * (1 - (1 - pre) * s / rail)
    acc = f / M - G * math.sin(math.radians(10))
    v = np.sqrt(np.maximum(2 * np.cumsum(acc) * (s[1] - s[0]), 0))
    t = np.trapezoid(1 / np.maximum(v[1:], 0.5), s[1:])
    return dict(a_peak_g=round(f0 / W, 2), a_mean_g=round(float(np.mean(f)) / W, 2),
                force_peak_N=round(f0, 1), time_s=round(float(t), 3),
                energy_J=round(work, 1))


def recovery():
    out = {}
    # belly landing: touch down at 1.3 V_s into a 4 m/s headwind, slide on grass (mu 0.4)
    v_td = 1.3 * rd3.v_stall()
    for wind in (0.0, 4.0):
        gs = v_td - wind
        out[f"belly, wind {wind:.0f}"] = dict(ground_speed=round(gs, 2),
                                             slide_m=round(gs ** 2 / (2 * 0.4 * G), 1),
                                             energy_J=round(0.5 * M * gs ** 2, 1))
    # final approach from 30 m with the motor at idle: RD-3 has no flaps, so its path can be
    # no steeper than its best glide (L/D 14, 4.1 deg) without speeding up; plan 4 deg
    glide = math.degrees(math.atan(1 / 14.03))
    out["approach"] = dict(best_glide_deg=round(glide, 1), path_deg=4.0,
                           distance_from_30m=round(30 / math.tan(math.radians(4)), 0),
                           sink_ms=round(v_td * math.sin(math.radians(4)), 2))
    # parachute: round canopy, Cd 1.5 on its flat area (ASSUMED), target 5 m/s
    for vz in (4.0, 5.0):
        area = 2 * W / (RHO * 1.5 * vz ** 2)
        d = math.sqrt(4 * area / math.pi)
        t_fall = 120.0 / vz
        out[f"parachute {vz:.0f} m/s"] = dict(area_m2=round(area, 2), diameter_m=round(d, 2),
                                             fall_s=round(t_fall, 1),
                                             drift_6ms_m=round(6.0 * t_fall),
                                             impact_J=round(0.5 * M * vz ** 2, 1),
                                             like_drop_m=round(vz ** 2 / (2 * G), 2))
    # hook on a line: stop from 16 m/s air speed in 3 m or 6 m of line travel
    for stop in (3.0, 6.0):
        a = 16.0 ** 2 / (2 * stop)
        out[f"hook, {stop:.0f} m"] = dict(a_mean_g=round(a / G, 2), time_s=round(16.0 / a, 2))
    return out


def main():
    OUT.mkdir(exist_ok=True)
    hl, need, tracks = hand_launch()
    print(f"RD-3 {M:.3f} kg, stall {rd3.v_stall():.2f} m/s; pod angle at CL max "
          f"{math.degrees(A_STALL):.1f} deg")
    print("1 hand launch (throw speed: lowest height, slowest speed, max alpha):")
    for k, r in hl.items():
        print(f"   {k} m/s: {r}")
    print(f"   slowest throw that keeps RD-3 above 1 m and unstalled: {need} m/s")
    lau = {"bungee 3 m rail": launcher("bungee", 3.0), "bungee 5 m rail": launcher("bungee", 5.0),
           "catapult 3 m rail": launcher("catapult", 3.0),
           "catapult 1.5 m, 16 m/s": launcher("catapult", 1.5, v_out=16.0)}
    print("2 launchers to 14 m/s:", lau)
    rec = recovery()
    print("3 recovery:", rec)
    res = dict(mass=round(M, 3), v_stall=round(rd3.v_stall(), 2), hand=hl, hand_need=need,
               launchers=lau, recovery=rec)
    (OUT / "launch.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "launch.npz", **{f"hand_{int(k)}": v for k, v in tracks.items()})
    print("wrote results/launch.json, launch.npz")


if __name__ == "__main__":
    main()
