"""Lab 21.1: RD-2 on a one-degree-of-freedom roll rig, flown by a digital cascade controller.

The physics is Chapter 20's model (quadsim/model.py: rotors, motors, battery, rotor damping),
held so that the drone can only roll about a bearing through (or below) its centre of gravity.
The controller is what both autopilots run, in miniature:

    angle loop (P)  ->  rate loop (PID, D on the measured rate)  ->  mixer  ->  duty
    gyro: sampled at 8 kHz, 2nd-order low-pass (+ optional notch), read by the loop

Run:  python labs/ch21/rig/rig1dof.py            (all Lab 21.1 runs, about 3 minutes)
      python labs/ch21/rig/rig1dof.py step       (one run: 10 degree roll step)
Writes labs/ch21/results/rig_*.npz and rig.json.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
sys.path.insert(0, str(LAB))
sys.path.insert(0, str(LAB.parent / "ch20"))
import ctl                                   # noqa: E402
from quadsim import model as QM              # noqa: E402
from filters.biquad import LowPass2p, Notch, LowPass1   # noqa: E402

FAST_HZ = 8000.0          # gyro sampling (ICM-42688 class, Chapter 18)
GYRO_ND = math.radians(0.0028)               # rad/s per sqrt(Hz), Chapter 18
VIB_1X = 0.05             # rad/s on the gyro per motor at the rotor frequency: ASSUMED
VIB_2X = 0.20             # rad/s per motor at blade passage (2 blades): ASSUMED


class Rig:
    """The plant: roll angle phi, rate p and the four rotor speeds."""

    def __init__(self, P=None, d_below=0.0, cg_offset_y=0.0, esc_delay=ctl.ESC_DELAY):
        self.P = P or QM.Params()
        self.d = d_below                       # pivot this far below the CG (m)
        self.offset = cg_offset_y              # CG this far right of the bearing (m)
        self.j = self.P.inertia[0, 0] + self.P.mass * (d_below ** 2 + cg_offset_y ** 2)
        self.esc_delay = esc_delay
        duty, thrust, _ = QM.thrust_map(self.P)
        self.duty_tab, self.thrust_tab = duty, thrust
        self.ry = self.P.r[:, 1]
        self.t_hover = self.P.mass * QM.RD.G / 4
        self.t_min, self.t_max = 0.05 * thrust[-1], thrust[-1]

    def duty(self, thrust):
        return np.interp(thrust, self.thrust_tab, self.duty_tab)   # thrust linearisation

    def mix(self, l_cmd):
        """Roll moment (N m) -> four duties. Left rotors (y < 0) push up for a right roll."""
        t = self.t_hover - l_cmd * self.ry / (self.ry ** 2).sum()
        sat = bool(np.any(t < self.t_min) | np.any(t > self.t_max))
        return self.duty(np.clip(t, self.t_min, self.t_max)), sat

    def deriv(self, x, u):
        phi, p, om = x[0], x[1], x[2:]
        q = np.array([math.cos(phi / 2), math.sin(phi / 2), 0.0, 0.0])
        full = np.concatenate([[0, 0, -10, 0, 0, 0], q, [p, 0.0, 0.0], om])
        _, _, M, om_dot, _ = QM.forces(self.P, full, u, full=False)
        g = self.P.mass * QM.RD.G
        m_grav = g * (self.d * math.sin(phi) + self.offset * math.cos(phi))   # about the bearing
        dx = np.empty_like(x)
        dx[0] = p
        dx[1] = (M[0] + m_grav) / self.j
        dx[2:] = om_dot
        return dx

    def moment(self, x, u):
        phi, p, om = x[0], x[1], x[2:]
        q = np.array([math.cos(phi / 2), math.sin(phi / 2), 0.0, 0.0])
        full = np.concatenate([[0, 0, -10, 0, 0, 0], q, [p, 0.0, 0.0], om])
        return QM.forces(self.P, full, u, full=False)[2][0]


class Cascade:
    """Angle P -> rate PID, run every 1/loop_hz s. Gains in SI (ctl.GAINS)."""

    def __init__(self, g=None, loop_hz=ctl.LOOP_HZ, gyro_mode="fast", notch_hz=None,
                 notch_bw=40.0, notch_db=40.0, use_i=True):
        self.g = dict(ctl.GAINS, **(g or {}))
        self.loop_hz, self.dt = loop_hz, 1.0 / loop_hz
        self.mode = gyro_mode
        f_s = FAST_HZ if gyro_mode == "fast" else loop_hz
        self.lpf = LowPass2p(f_s, self.g["gyro_hz"])
        self.notch = Notch(f_s, notch_hz, notch_bw, notch_db) if notch_hz else None
        self.dlpf = LowPass1(loop_hz, self.g["d_hz"])
        self.use_i = use_i
        self.i_term = 0.0
        self.p_last = None
        self.p_f = 0.0

    def gyro_sample(self, p_meas):
        """One raw gyro sample through the notch and the low-pass."""
        v = self.notch.apply(p_meas) if self.notch else p_meas
        self.p_f = self.lpf.apply(v)
        return self.p_f

    def update(self, phi, phi_sp):
        g = self.g
        p = self.p_f
        p_sp = float(np.clip(g["k_ang"] * (phi_sp - phi), -g["rate_max"], g["rate_max"]))
        e = p_sp - p
        if self.p_last is None:
            self.p_last = p
        d_raw = -(p - self.p_last) / self.dt              # D on the measurement
        self.p_last = p
        d = self.dlpf.apply(d_raw)
        l_unsat = g["kp"] * e + self.i_term + g["kd"] * d
        l_cmd = float(np.clip(l_unsat, -ctl.L_MAX, ctl.L_MAX))
        if self.use_i and (l_cmd == l_unsat or np.sign(e) != np.sign(l_unsat)):
            self.i_term = float(np.clip(self.i_term + g["ki"] * e * self.dt,
                                        -g["i_max"], g["i_max"]))      # anti-windup
        return l_cmd, p_sp


def run(t_end=4.0, phi_sp=lambda t: 0.0, rig=None, ctrl=None, phi0=0.0, seed=1,
        vib=True, noise=True, open_loop=None):
    """Simulate; returns a dict of arrays. open_loop(t) -> roll moment bypasses the controller."""
    rig = rig or Rig()
    ctrl = ctrl or Cascade()
    rng = np.random.default_rng(seed)
    dt = 1.0 / FAST_HZ
    n_loop = int(round(FAST_HZ / ctrl.loop_hz)) if ctrl.mode == "fast" or True else 1
    x = np.concatenate([[phi0, 0.0], np.full(4, QM.RD.W_HOVER)])
    theta = rng.uniform(0, 2 * math.pi, 4)                # rotor angles (for vibration)
    u_now, _ = rig.mix(0.0)
    pending = []                                          # (time to apply, duty)
    l_cmd, p_sp, sat = 0.0, 0.0, False
    sig = GYRO_ND * math.sqrt(FAST_HZ / 2)
    n = int(round(t_end / dt))
    keep = max(1, int(FAST_HZ // 2000))                   # store at 2 kHz
    rec = {k: [] for k in ("t", "phi", "p", "p_meas", "p_f", "l_cmd", "l_act", "p_sp", "sat",
                           "u0", "om0", "phi_sp")}
    p_meas = 0.0
    for k in range(n):
        t = k * dt
        # ---- sensor (8 kHz): true rate + vibration + white noise
        p_meas = x[1]
        if vib:
            p_meas += (VIB_1X * np.sin(theta) + VIB_2X * np.sin(2 * theta + 0.7)).sum() / 2
        if noise:
            p_meas += sig * rng.standard_normal()
        if ctrl.mode == "fast":
            ctrl.gyro_sample(p_meas)
        # ---- controller tick
        if k % n_loop == 0:
            if ctrl.mode != "fast":
                ctrl.gyro_sample(p_meas)
            if open_loop is not None:
                l_cmd, p_sp = open_loop(t), 0.0
            else:
                l_cmd, p_sp = ctrl.update(x[0] + (0.0005 * rng.standard_normal() if noise
                                                  else 0.0), phi_sp(t))
            u_new, sat = rig.mix(l_cmd)
            # computed now, sent at the next tick, reaches the propeller after the ESC delay
            pending.append((t + ctrl.dt + rig.esc_delay, u_new))
        while pending and pending[0][0] <= t + 1e-12:
            u_now = pending.pop(0)[1]
        if k % keep == 0:
            rec["t"].append(t); rec["phi"].append(x[0]); rec["p"].append(x[1])
            rec["p_meas"].append(p_meas); rec["p_f"].append(ctrl.p_f)
            rec["l_cmd"].append(l_cmd); rec["l_act"].append(rig.moment(x, u_now))
            rec["p_sp"].append(p_sp); rec["sat"].append(sat); rec["u0"].append(u_now[2])
            rec["om0"].append(x[2]); rec["phi_sp"].append(phi_sp(t))
        # ---- physics: RK4 over one fast step
        k1 = rig.deriv(x, u_now)
        k2 = rig.deriv(x + 0.5 * dt * k1, u_now)
        k3 = rig.deriv(x + 0.5 * dt * k2, u_now)
        k4 = rig.deriv(x + dt * k3, u_now)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        theta = (theta + x[2:] * dt) % (2 * math.pi)
        if abs(x[0]) > math.radians(120):                 # it fell over on the rig stops
            break
    return {k: np.array(v) for k, v in rec.items()}


def actuator_gain(rig=None, l_cmd=0.5):
    """Moment the rotors really make per commanded moment, motors settled, body held level.
    Above 1 because the thrust map was measured with all four motors together (the battery
    sags); in a roll one side speeds up while the other slows, so the bus hardly moves."""
    rig = rig or Rig()
    u, _ = rig.mix(l_cmd)
    x = np.concatenate([[0.0, 0.0], np.full(4, QM.RD.W_HOVER)])
    for _ in range(20000):
        x[2:] += rig.deriv(x, u)[2:] / FAST_HZ
    return rig.moment(x, u) / l_cmd


def info(r, t0, t1, target):
    """Step measures on the roll angle between t0 and t1 for a step to `target` (rad)."""
    m = (r["t"] >= t0) & (r["t"] <= t1)
    t, y = r["t"][m] - t0, r["phi"][m]
    return ctl.step_info(t, y, final=target)


def step_sp(amp_deg=10.0, t_on=0.5, t_off=2.5):
    a = math.radians(amp_deg)
    return lambda t: a if t_on <= t < t_off else 0.0


def main(which="all"):
    ctl.RESULTS.mkdir(exist_ok=True)
    out = {}

    def save(name, r, **meta):
        np.savez_compressed(ctl.RESULTS / f"rig_{name}.npz", **r)
        out[name] = meta
        print(name, {k: (round(v, 4) if isinstance(v, float) else v) for k, v in meta.items()})

    # 1. 10 degree step, nominal model, 400 Hz
    r = run(4.0, step_sp(10))
    i = info(r, 0.5, 2.5, math.radians(10))
    save("step", r, **i, max_l=float(np.abs(r["l_act"]).max()))
    if which == "step":
        return
    # 2. same controller on Lab 20.3's hidden truth: inertia +12 %, rotors 20 % heavier, ESC 3 ms
    P = QM.Params()
    P = P.copy(inertia=P.inertia * 1.12, j_rotor=P.j_rotor * 1.2)
    r = run(4.0, step_sp(10), rig=Rig(P, esc_delay=ctl.TRUTH["esc_delay"]))
    save("truth", r, **info(r, 0.5, 2.5, math.radians(10)))
    # 3. CG 5 mm to the right of the bearing: a steady disturbance moment; with and without I
    out["actuator_gain"] = float(actuator_gain())
    print("actuator gain", round(out["actuator_gain"], 4))
    for name, use_i in (("offset_pi", True), ("offset_p", False)):
        r = run(6.0, rig=Rig(cg_offset_y=0.005), ctrl=Cascade(use_i=use_i))
        tail = r["t"] > 5.0
        save(name, r, final_deg=float(np.degrees(r["phi"][tail].mean())),
             peak_deg=float(np.degrees(np.abs(r["phi"]).max())))
    # 4. big step: 60 degrees, the rate limit and the motors saturate
    r = run(4.0, step_sp(60))
    save("big", r, **info(r, 0.5, 2.5, math.radians(60)),
         sat_frac=float(np.mean(r["sat"][(r["t"] > 0.5) & (r["t"] < 2.5)])))
    # 4b. stiffer angle loops: does zeta = 0.5 sqrt(w_rate / k) predict the overshoot?
    for k in (10.0, 20.0):
        r = run(3.0, step_sp(10), ctrl=Cascade(g=dict(k_ang=k)))
        save(f"kang{k:.0f}", r, **info(r, 0.5, 2.5, math.radians(10)))
    # 5. pivot 20 mm below the CG (an inverted pendulum): open loop falls; closed loop holds
    rig = Rig(d_below=0.020)
    r = run(1.5, rig=rig, phi0=math.radians(1), open_loop=lambda t: 0.0, vib=False,
            noise=False)
    k = np.argmax(np.abs(r["phi"]) > math.radians(30)) if np.any(np.abs(r["phi"]) >
                                                                  math.radians(30)) else -1
    save("pend_open", r, t_30deg=float(r["t"][k]) if k >= 0 else None)
    r = run(4.0, step_sp(10), rig=Rig(d_below=0.020))
    m = (r["t"] > 2.3) & (r["t"] < 2.5)
    save("pend_closed", r, **info(r, 0.5, 2.5, math.radians(10)),
         at_2s_deg=float(np.degrees(r["phi"][m].mean())))
    (ctl.RESULTS / "rig.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "all")
