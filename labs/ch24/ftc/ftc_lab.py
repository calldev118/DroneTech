"""Lab 24.3 (Section 24.7): losing a propeller.

  acai      how much control authority is left (Du, Quan and Cai's index) for RD-2 as a
            quad, a PNPNPN hexacopter and a PPNNPN hexacopter, all rotors and one failed
  spin      the quad's only way to stay up on three rotors: spin about a 'primary axis'
            (Mueller and D'Andrea). Equilibria for thrust ratios rho = f2 / f3
  quad      motor 1 stops at 3 s in hover at 10 m: the spinning controller told at once,
            told after 40 ms of ESC rpm evidence, and on a lighter drone with 3x quicker
            motors; and the same controller started from the spinning equilibrium
  hex       RD-2's parts on a six-arm frame (PNPNPN, 2.15 kg ASSUMED): motor 1 stops at 3 s;
            ArduPilot-style PID not told, INDI not told, INDI whose mixer drops the motor
            after the ESC check (what PX4's CA_FAILURE_MODE = 1 does)

Run:  python labs/ch24/ftc/ftc_lab.py [acai|spin|quad|hex]     (about 7 minutes)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import acl                                                              # noqa: E402
from rd2adv import direct as D, ftc as F, plant as PL, traj as TR      # noqa: E402

C_ARM = 2.5e-5      # N m s^2: arm and body drag against spinning (ASSUMED)
HEX_MASS = 2.15     # kg: RD-2 + two motors, propellers, ESCs, longer frame (ASSUMED)
HEX_J = np.diag([0.0209, 0.0265, 0.0385])   # kg m^2 (ASSUMED, scaled from RD-2)


def acai_part():
    res = {}
    W = np.array([PL.MASS * PL.G, 0, 0, 0])
    Wh = np.array([HEX_MASS * PL.G, 0, 0, 0])
    quad = PL.Mixer(PL.R_HUB, PL.SPIN)
    r, s = PL.hex_frame()
    hexa = PL.Mixer(r, s)
    s2 = np.array([1.0, 1.0, -1.0, -1.0, 1.0, -1.0])           # PPNNPN (Du et al.)
    hexb = PL.Mixer(r, s2)
    for name, mx, G in (("quad", quad, W), ("hex_PNPNPN", hexa, Wh), ("hex_PPNNPN", hexb, Wh)):
        full = F.acai(mx.B, mx.f_max, G)
        lost = []
        for k in range(mx.n):
            keep = [j for j in range(mx.n) if j != k]
            lost.append(F.acai(mx.B[:, keep], mx.f_max, G))
        res[name] = dict(all=full, one_failed=lost, f_max=mx.f_max)
        print(f"ACAI {name:11s}: all rotors {full:6.3f}; one failed: "
              + ", ".join(f"{v:6.3f}" for v in lost))
    acl.save("acai", res)


def spin_part():
    res = []
    for rho in (0.0, 0.2, 0.4, 0.5, 0.6, 0.8, 1.0):
        eq = F.equilibrium(rho)
        f = eq["thrust"]
        row = dict(rho=rho, ok=bool(eq["ok"]), spin=float(np.linalg.norm(eq["w"])),
                   spin_dps=float(np.degrees(np.linalg.norm(eq["w"]))),
                   n_tilt=float(eq["tilt_deg"]), thrust=[float(v) for v in f],
                   feasible=bool(f.max() <= PL.F_MAX))
        res.append(row)
        print(f"rho {rho:.1f}: spin {row['spin']:5.1f} rad/s ({row['spin_dps']:5.0f} deg/s),"
              f" axis tilt {row['n_tilt']:4.1f} deg, thrusts {np.round(f, 2)} N,"
              f" {'feasible' if row['feasible'] else 'beyond F_max ' + format(PL.F_MAX, '.2f')}")
    acl.save("spin", {"rows": res})


def quad_case(rho=0.6, told=True, P=None, start_spinning=False, t_end=22.0):
    P = P or acl.MD.Params()
    deriv, undo = acl.fcl.external_moment(lambda t, x: -C_ARM * np.linalg.norm(x[10:13]) * x[10:13])
    normal = acl.FC.FlightController(acl.fcl.params(**acl.fcl.RD2_RATE), acl.DT, P)
    ftc = F.FTC(normal, rho=rho, P=P)
    t_fail = 0.0 if start_spinning else 3.0
    x0, events = None, [(3.0, lambda s: s.P.motor_ok.__setitem__(0, 0.0))]
    if start_spinning:
        P.motor_ok[0] = 0.0
        eq = F.equilibrium(rho, P)
        n = eq["n"]
        ax = np.cross(n, [0, 0, -1.0])
        ang = math.atan2(np.linalg.norm(ax), n @ [0, 0, -1.0])
        ax = ax / np.linalg.norm(ax)
        q = np.concatenate([[math.cos(ang / 2)], math.sin(ang / 2) * ax])
        x0 = acl.MD.state0([0, 0, -10.0], 4, q=q)
        x0[10:13], x0[13:] = eq["w"], eq["om"]
        events = []

    def sp(t):
        deriv.t = t
        return {"mode": "pos", "pos": (0, 0, -10.0), "yaw": 0.0, "land_at": t_fail + 7.0,
                "land_speed": 1.0, "told_failed": told and t >= t_fail}
    try:
        log, _ = acl.fly(ftc, t_end, sp, P=P, x0=x0, events=events)
    finally:
        undo()
    t = log["t"]
    tilt = acl.tilt_deg(log["q"])
    after = t >= t_fail
    over = np.where(after & (tilt > 60))[0]
    hit = np.where(after & (log["p"][:, 2] > -0.05))[0]
    out = dict(detected=ftc.failed_at, tilt_max=float(tilt[after].max()),
               t_tilt60=float(t[over[0]] - t_fail) if len(over) else None,
               ground_t=float(t[hit[0]] - t_fail) if len(hit) else None,
               ground_speed=float(np.linalg.norm(log["v"][hit[0]])) if len(hit) else None,
               drift=float(np.linalg.norm(log["p"][hit[0] if len(hit) else -1, :2])),
               spin_max=float(np.linalg.norm(log["w"][after], axis=1).max()))
    return out, log


def quad_part():
    res, arrays = {}, {}
    light = acl.MD.Params(mass=1.4, v_ocv=16.8, j_rotor=acl.RD.J_ROTOR * 0.33)
    for name, kw in (("told", dict(told=True)), ("detect40ms", dict(told=False)),
                     ("light_fast", dict(told=True, P=light)),
                     ("spinning", dict(start_spinning=True, t_end=18.0))):
        out, log = quad_case(**kw)
        res[name] = out
        arrays[name + "_t"], arrays[name + "_tilt"] = log["t"][::4], acl.tilt_deg(log["q"][::4])
        arrays[name + "_p"], arrays[name + "_w"] = log["p"][::4], log["w"][::4]
        arrays[name + "_om"] = log["om"][::4]
        print(f"quad {name:10s}: tilt max {out['tilt_max']:5.1f} deg, 60 deg after"
              f" {out['t_tilt60']} s, ground after {out['ground_t']} s at"
              f" {out['ground_speed']} m/s, spin max {out['spin_max']:.1f} rad/s")
    acl.save("quad_ftc", res, **arrays)


def hex_part():
    res, arrays = {}, {}
    r, spin = PL.hex_frame()
    w0 = acl.RD.W_HOVER * math.sqrt(HEX_MASS / PL.MASS * 4 / 6)
    for name, inner, aware in (("pid_blind", "pid", False), ("indi_blind", "indi", False),
                               ("indi_aware", "indi", True)):
        P = acl.MD.Params(mass=HEX_MASS, inertia=HEX_J, r=r, spin=spin)
        mix = PL.Mixer(r, spin, P)
        tr = TR.HoverLand((0, 0, -10.0), t_land=10.0)
        c = D.DirectFC(tr, inner=inner, mass=HEX_MASS, inertia=HEX_J, mixer=mix,
                       pos_wn=1.6, att_p=6.0, rate_k=15.0)
        ctl = F.AwareFC(c, aware=aware)
        log, _ = acl.fly(ctl, 22.0, lambda t: {}, P=P,
                         x0=acl.MD.state0([0, 0, -10.0], 6, w_rotor=w0),
                         events=[(3.0, lambda s: s.P.motor_ok.__setitem__(0, 0.0))])
        t = log["t"]
        m = (t > 3.0) & (t < 10.0)
        eul = np.degrees(log["euler"])
        land = np.where(log["p"][:, 2] > -0.05)[0]
        out = dict(detected=None if ctl.detected is None else ctl.detected[0] - 3.0,
                   tilt_max=float(acl.tilt_deg(log["q"][m]).max()),
                   pos_dev_max=float(np.linalg.norm(log["p"][m] - [0, 0, -10], axis=1).max()),
                   yaw_drift=float(np.abs(eul[m, 2]).max()),
                   land_xy=float(np.linalg.norm(log["p"][land[0], :2])) if len(land) else None,
                   om_after=[float(v) for v in log["om"][np.argmin(abs(t - 8.0))]])
        res[name] = out
        arrays[name + "_t"], arrays[name + "_tilt"] = t[::4], acl.tilt_deg(log["q"][::4])
        arrays[name + "_p"], arrays[name + "_om"] = log["p"][::4], log["om"][::4]
        print(f"hex {name:10s}: detected {out['detected']}, tilt max {out['tilt_max']:5.1f} deg,"
              f" off position up to {out['pos_dev_max']:5.2f} m, yaw off up to"
              f" {out['yaw_drift']:5.1f} deg, rotor speeds at 8 s {np.round(out['om_after'], 0)}")
    acl.save("hex_ftc", res, **arrays)


if __name__ == "__main__":
    parts = {"acai": acai_part, "spin": spin_part, "quad": quad_part, "hex": hex_part}
    for p in sys.argv[1:] or list(parts):
        parts[p]()
