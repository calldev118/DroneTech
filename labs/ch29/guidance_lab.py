"""Lab 29.5: the wind triangle and two guidance laws for RD-3 (fixed wing, 16 m/s).

    tools/venv/bin/python labs/ch29/guidance_lab.py         # a few seconds

1. Wind triangle: crab angle, ground speed, and the cost of wind on an out-and-back leg.
2. A 3 km leg due north, RD-3 starting 150 m west of it, wind 6 m/s from the east
   (ASSUMED, a moderate breeze). Two laws:
   - "nose at the waypoint": turn the nose toward waypoint B (what a first program does)
   - ArduPilot's L1 controller, AP_L1_Control::update_waypoint() (4.7.3), defaults
     PERIOD 17, DAMPING 0.75, XTRACK_I 0.02, ported line by line below.
3. L1 with PERIOD 10, 17 and 25: how the look-ahead distance changes the capture.
Writes results/guidance.json and results/guidance_series.npz.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
G = 9.80665
VA = 16.0                         # RD-3 cruise airspeed, m/s
ROLL_LIMIT = np.radians(45)       # RD-3 ROLL_LIMIT_DEG
TAU_ROLL = 0.4                    # roll response time constant, s, ASSUMED
WIND = np.array([0.0, -6.0])      # north, east (m/s): blowing toward the west
DT, T_END = 0.02, 260.0
A, B = np.array([0.0, 0.0]), np.array([3000.0, 0.0])


def cross(a, b):                  # ArduPilot's Vector2f operator %
    return a[0] * b[1] - a[1] * b[0]


def wind_triangle(track_deg, wind_from_deg, wind_speed, va=VA):
    """Heading to fly and ground speed for a desired track (all degrees true)."""
    w_to = np.radians(wind_from_deg + 180)
    tr = np.radians(track_deg)
    wx = wind_speed * np.sin(w_to - tr)                     # wind across the track
    wl = wind_speed * np.cos(w_to - tr)                     # wind along the track
    crab = np.arcsin(-wx / va)
    return dict(heading=(track_deg + np.degrees(crab)) % 360, crab=np.degrees(crab),
                ground_speed=va * np.cos(crab) + wl)


class L1:
    """AP_L1_Control::update_waypoint(), track-following branch, and nav_roll_cd()."""

    def __init__(self, period=17.0, damping=0.75, xtrack_i_gain=0.02):
        self.period, self.damping, self.gain_i = period, damping, xtrack_i_gain
        self.xtrack_i = 0.0

    def roll(self, pos, vel_ground, dt):
        gs = max(np.linalg.norm(vel_ground), 0.1)
        k_l1 = 4.0 * self.damping * self.damping
        l1 = max(0.3183099 * self.damping * self.period * gs, 0.0)
        ab = (B - A) / np.linalg.norm(B - A)
        a_air = pos - A
        xtrack = cross(a_air, ab)
        nu2 = np.arctan2(cross(vel_ground, ab), vel_ground @ ab)
        sine_nu1 = np.clip(xtrack / max(l1, 0.1), -0.7071, 0.7071)
        nu1 = np.arcsin(sine_nu1)
        if abs(nu1) < np.radians(5):
            self.xtrack_i = np.clip(self.xtrack_i + nu1 * self.gain_i * dt, -0.1, 0.1)
        nu = np.clip(nu1 + self.xtrack_i + nu2, -1.5708, 1.5708)
        lat_acc = k_l1 * gs * gs / l1 * np.sin(nu)
        return np.arctan(lat_acc / G), l1


class NoseAtWaypoint:
    """Turn so the nose points at B; bank in proportion to the heading error."""

    def __init__(self, tau=2.0):
        self.tau = tau

    def roll(self, pos, vel_ground, dt, heading=0.0):
        d = B - pos
        err = (np.arctan2(d[1], d[0]) - heading + np.pi) % (2 * np.pi) - np.pi
        return np.arctan(VA * err / self.tau / G), None


def fly(law, start=(0.0, -150.0), wind=WIND):
    pos = np.array(start, float)
    psi, phi = 0.0, 0.0                                     # heading north, wings level
    out = []
    for k in range(int(T_END / DT)):
        vel = VA * np.array([np.cos(psi), np.sin(psi)]) + wind
        if isinstance(law, NoseAtWaypoint):
            phi_cmd, l1 = law.roll(pos, vel, DT, psi)
        else:
            phi_cmd, l1 = law.roll(pos, vel, DT)
        phi_cmd = np.clip(phi_cmd, -ROLL_LIMIT, ROLL_LIMIT)
        phi += (phi_cmd - phi) * DT / TAU_ROLL
        psi += G * np.tan(phi) / VA * DT                     # coordinated turn
        pos = pos + vel * DT
        xt = cross(pos - A, (B - A) / np.linalg.norm(B - A))
        out.append((k * DT, pos[0], pos[1], np.degrees(psi), np.degrees(phi), xt))
        if pos[0] >= B[0]:
            break
    return np.array(out)


def score(tr):
    t, xt = tr[:, 0], tr[:, 5]
    inside = np.abs(xt) < 2.0
    settle = None
    for i in range(len(t)):                                 # stays within 2 m from here on
        if inside[i:].all():
            settle = float(t[i])
            break
    first = int(np.argmax(np.abs(xt) < 5.0)) if (np.abs(xt) < 5).any() else len(t) - 1
    overshoot = float(np.max(-np.sign(xt[0]) * xt[first:])) if first < len(t) - 1 else 0.0
    return dict(time_s=float(t[-1]), settle_2m_s=settle, overshoot_m=max(overshoot, 0.0),
                worst_offset_m=float(np.abs(xt).max()), end_offset_m=float(xt[-1]),
                end_heading_deg=float(tr[-1, 3]), max_bank_deg=float(np.abs(tr[:, 4]).max()),
                path_m=float(np.sum(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])))))


def main():
    RES.mkdir(exist_ok=True)
    out = {"assumed": dict(wind_ms=float(np.linalg.norm(WIND)), tau_roll=TAU_ROLL)}
    wt = wind_triangle(0, 90, 6.0)
    out["triangle"] = wt
    head = wind_triangle(0, 0, 6.0)["ground_speed"]          # into the wind
    tail = wind_triangle(180, 0, 6.0)["ground_speed"]
    out["out_and_back"] = dict(head_gs=head, tail_gs=tail, leg_m=2000,
                               time_wind=2000 / head + 2000 / tail, time_calm=4000 / VA)
    print(f"track 000 deg, wind from 090 at 6 m/s: heading {wt['heading']:.1f}, crab "
          f"{wt['crab']:.1f} deg, ground speed {wt['ground_speed']:.2f} m/s")
    print(f"out and back 2 km each way: {out['out_and_back']['time_wind']:.1f} s in wind, "
          f"{out['out_and_back']['time_calm']:.1f} s calm")
    ser = {}
    for name, law in (("nose", NoseAtWaypoint()), ("l1", L1())):
        tr = fly(law)
        out[name] = score(tr)
        ser[name] = tr.astype(np.float32)
        print(f"{name:5s}: {out[name]}")
    out["l1_period"] = {}
    for per in (10, 17, 25):
        tr = fly(L1(period=per))
        s = score(tr)
        s["l1_dist_m"] = 0.3183099 * 0.75 * per * wt["ground_speed"]
        out["l1_period"][str(per)] = s
        ser[f"l1_p{per}"] = tr.astype(np.float32)
        print(f"  PERIOD {per}: L1 {s['l1_dist_m']:.1f} m, settle {s['settle_2m_s']}, "
              f"overshoot {s['overshoot_m']:.2f} m, max bank {s['max_bank_deg']:.1f}")
    (RES / "guidance.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "guidance_series.npz", **ser)


if __name__ == "__main__":
    main()
