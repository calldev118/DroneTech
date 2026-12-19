"""Switch-level simulation of RD-2's motor on a three-phase inverter (Sections 13.4, 13.5, 13.8).

The motor is a star-connected PMSM with sinusoidal back-EMF; the ESC is six MOSFETs switching at
24 kHz, simulated in 0.25 us steps. Two ways of driving it:
  six-step  two phases on, one floating, switched every 60 electrical degrees (most hobby ESCs)
  FOC       all three phases on, currents kept sinusoidal and at right angles to the magnets
The speed is held constant (the propeller's inertia lets it change only slowly), so each run
shows the steady waveforms at one operating point.

Run: python3 labs/ch13/drive/sim.py   (about half a minute; writes results/drive_*.csv)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402

TWO_PI_3 = 2 * math.pi / 3
VF = 0.7                     # V, body-diode drop of a MOSFET


class Machine:
    """Per-phase circuit constants of a Motor (DC-equivalent KV -> sinusoidal back-EMF)."""

    def __init__(self, m, l_ll=None):
        self.m = m
        self.r = m.rm / 2                                   # ohm per phase
        self.l = (m.l_ll if l_ll is None else l_ll) / 2     # H per phase
        self.pp = m.pp
        # With six-step drive at no load the bus balances the line-to-line back-EMF averaged over
        # its 60-degree window: (3/pi) sqrt(3) E_ph,peak = rpm / KV. So E_ph,peak = k_e x rpm:
        self.ke_rpm = math.pi / (3 * math.sqrt(3)) / m.kv  # phase peak volts per rpm
        self.t_noload = m.kt * m.io                         # N m lost in iron and bearings

    def lam(self):
        """Flux linkage per phase, V s per electrical radian."""
        return self.ke_rpm / (self.pp * M.RPM2RAD)


def run(mc, rpm, vbus, mode, duty=1.0, iq_ref=0.0, adv_deg=0.0, cycles=8, keep=2,
        f_pwm=24e3, dt=0.25e-6, sync_rect=True):
    """Simulate `cycles` electrical cycles; return the last `keep` cycles and averages.

    mode "six": six-step at `duty` (high-side PWM, synchronous rectification), commutation
        `adv_deg` electrical degrees early.
    mode "foc": PI current control of id (to 0) and iq (to iq_ref), sampled once per PWM period,
        space-vector PWM (min-max injection), centre-aligned carrier.
    """
    we = rpm * M.RPM2RAD * mc.pp
    lam = mc.lam()
    f_e = we / (2 * math.pi)
    n = int(round(cycles / f_e / dt))
    n_keep = int(round(keep / f_e / dt))
    t_pwm = 1 / f_pwm
    i = [0.0, 0.0, 0.0]
    floating = [False, False, False]
    # FOC controller state
    kp = mc.l * 2 * math.pi * 2000           # 2 kHz current-loop bandwidth
    ki = mc.r * 2 * math.pi * 2000
    integ_d = integ_q = 0.0
    duties = [0.5, 0.5, 0.5]
    next_sample = 0.0
    rec = []
    acc = dict(torque=0.0, ibus=0.0, cu=0.0, n=0)
    for k in range(n):
        t = k * dt
        th = we * t
        e = [-we * lam * math.sin(th - j * TWO_PI_3) for j in range(3)]
        carrier = (t % t_pwm) / t_pwm
        tri = 2 * carrier if carrier < 0.5 else 2 * (1 - carrier)     # centre-aligned 0..1..0
        vt = [0.0, 0.0, 0.0]
        active = [True, True, True]
        if mode == "six":
            ea = [-math.sin(th + math.radians(adv_deg) - j * TWO_PI_3) for j in range(3)]
            hi = max(range(3), key=lambda j: ea[j])
            lo = min(range(3), key=lambda j: ea[j])
            fl = 3 - hi - lo
            on = tri < duty
            vt[hi] = vbus if on else 0.0                    # off: low MOSFET on (sync. rect.)
            if not on and not sync_rect:
                vt[hi] = -VF if i[hi] > 0 else 0.0
            vt[lo] = 0.0
            for j in (hi, lo):
                floating[j] = False
            # the third phase: its diodes carry any current left from before, then it floats
            if abs(i[fl]) > 1e-9 and not floating[fl]:
                vt[fl] = -VF if i[fl] > 0 else vbus + VF
            else:
                i[fl] = 0.0
                floating[fl] = True
                active[fl] = False
        else:
            if t >= next_sample:                            # sample currents, update PI
                next_sample += t_pwm
                ia, ib = i[0], i[1]
                al, be = ia, (ia + 2 * ib) / math.sqrt(3)   # Clarke
                c, s = math.cos(th), math.sin(th)
                idm, iqm = al * c + be * s, -al * s + be * c    # Park
                ed, eq = 0.0 - idm, iq_ref - iqm
                integ_d += ki * ed * t_pwm
                integ_q += ki * eq * t_pwm
                vd = kp * ed + integ_d - we * mc.l * iqm             # decoupling terms
                vq = kp * eq + integ_q + we * mc.l * idm + we * lam  # + back-EMF feed-forward
                va, vb_ = vd * c - vq * s, vd * s + vq * c          # inverse Park
                v3 = [va, -0.5 * va + math.sqrt(3) / 2 * vb_, -0.5 * va - math.sqrt(3) / 2 * vb_]
                off = (max(v3) + min(v3)) / 2                       # min-max injection = SVPWM
                duties = [min(1.0, max(0.0, 0.5 + (v - off) / vbus)) for v in v3]
            for j in range(3):
                vt[j] = vbus if tri < duties[j] else 0.0
        # star point: from KCL over the phases that conduct
        S = [j for j in range(3) if active[j]]
        vn = sum(vt[j] - mc.r * i[j] - e[j] for j in S) / len(S)
        for j in S:
            di = (vt[j] - vn - mc.r * i[j] - e[j]) / mc.l * dt
            new = i[j] + di
            if mode == "six" and not floating[j] and j not in (hi, lo) and new * i[j] < 0:
                new = 0.0                                    # diode current reached zero
                floating[j] = True
            i[j] = new
        res = sum(i)                                         # keep KCL exact after a clamp
        if abs(res) > 1e-12:
            live = [j for j in range(3) if i[j] != 0.0]
            for j in live:
                i[j] -= res / len(live)
        torque = sum(e[j] * i[j] for j in range(3)) / (rpm * M.RPM2RAD)
        ibus = sum(i[j] for j in range(3) if vt[j] >= vbus - 1e-9)
        if k >= n - n_keep:
            acc["torque"] += torque
            acc["ibus"] += ibus
            acc["cu"] += mc.r * sum(x * x for x in i)
            acc["n"] += 1
            if k % 4 == 0:
                vfl = [vn + e[j] if not active[j] else vt[j] for j in range(3)]
                rec.append((t, th % (2 * math.pi), *i, *e, *vfl, vn, torque, ibus))
    nk = acc["n"]
    out = dict(torque=acc["torque"] / nk, ibus=acc["ibus"] / nk, p_cu=acc["cu"] / nk,
               rpm=rpm, vbus=vbus, mode=mode, duty=duty, adv=adv_deg)
    arr = np.array(rec)
    out["i_rms"] = float(np.sqrt(np.mean(arr[:, 2:5] ** 2)))
    out["ripple"] = float((arr[:, 12].max() - arr[:, 12].min()) / max(1e-9, abs(out["torque"])))
    # the slow part of the ripple: torque averaged over each PWM period (what the propeller feels
    # and the ear hears; the PWM-frequency part is above 20 kHz and smoothed by inertia)
    w = max(1, int(round(t_pwm / (4 * dt))))
    slow = np.convolve(arr[:, 12], np.ones(w) / w, mode="valid")
    out["ripple_slow"] = float((slow.max() - slow.min()) / max(1e-9, abs(out["torque"])))
    out["p_in"] = out["ibus"] * vbus
    out["p_mech"] = out["torque"] * rpm * M.RPM2RAD
    return out, arr


def solve(mc, rpm, vbus, mode, torque, **kw):
    """Find the duty (six-step) or iq (FOC) that gives the mean torque wanted."""
    if mode == "six":
        lo, hi = 0.05, 1.0
        for _ in range(18):
            d = 0.5 * (lo + hi)
            r, _ = run(mc, rpm, vbus, "six", duty=d, **kw)
            lo, hi = (d, hi) if r["torque"] < torque else (lo, d)
        return run(mc, rpm, vbus, "six", duty=0.5 * (lo + hi), **kw)
    iq = torque / (1.5 * mc.pp * mc.lam())
    for _ in range(3):                                         # small correction for ripple
        r, a = run(mc, rpm, vbus, "foc", iq_ref=iq, **kw)
        iq *= torque / r["torque"]
    return run(mc, rpm, vbus, "foc", iq_ref=iq, **kw)


def save(path, arr):
    hdr = ["t_s", "theta_e", "ia", "ib", "ic", "ea", "eb", "ec", "va", "vb", "vc", "vn",
           "torque", "ibus"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(hdr)
        for row in arr:
            w.writerow([f"{x:.6g}" for x in row])


def main():
    M.RESULTS.mkdir(exist_ok=True)
    m = M.Motor.mn2212(780)
    mc = Machine(m)
    vbus = 15.0                               # V at the ESC in hover (pack at about half charge)
    rpm_h, q_h, _ = M.rd2_hover()
    t_need = q_h + mc.t_noload
    print(f"{m.name}: R {mc.r*1e3:.1f} mOhm/phase, L {mc.l*1e6:.1f} uH/phase, {mc.pp} pole pairs, "
          f"lambda {mc.lam()*1e3:.3f} mV s/rad")
    print(f"Hover: {rpm_h:.0f} rpm, f_e {rpm_h*mc.pp/60:.0f} Hz, torque {q_h:.4f} + {mc.t_noload:.4f}"
          f" N m (no-load loss)")
    rows = []
    for mode in ("six", "foc"):
        r, arr = solve(mc, rpm_h, vbus, mode, t_need)
        save(M.RESULTS / f"drive_{mode}_hover.csv", arr)
        rows.append(r)
        r["mod"] = r["duty"] if mode == "six" else max(abs(x) for x in arr[:, 8:11].ravel()) / vbus
        print(f"  {mode:3s}: duty {r['duty']:.3f} torque {r['torque']:.4f} ripple {r['ripple']*100:5.1f} %"
              f" slow {r['ripple_slow']*100:5.1f} % I_rms {r['i_rms']:.2f} A copper {r['p_cu']:.2f} W bus {r['ibus']:.2f} A "
              f"P_in {r['p_in']:.1f} W P_mech {r['p_mech']:.1f} W")
    six, foc = rows
    print(f"  FOC copper loss / six-step: {foc['p_cu']/six['p_cu']:.3f}; "
          f"ideal theory (sine back-EMF) 0.912")

    # the floating phase during six-step (sensorless view), 1.5 cycles
    _, arr = run(mc, rpm_h, vbus, "six", duty=six["duty"], cycles=8, keep=2)
    save(M.RESULTS / "drive_six_sensorless.csv", arr)

    # full throttle: how much does the winding inductance cost, and what does advance buy back?
    print("\nFull duty at 15.0 V, fixed speed: mean torque (N m) and DC-model equivalent current")
    out = []
    for rpm in (6000, 6500, 7000, 7500, 8000):
        line = [rpm]
        for lab, kw in (("L~0", dict(l_ll=2e-6)), ("L", {}), ("L adv15", dict(adv=15)),
                        ("L adv30", dict(adv=30))):
            mcx = Machine(m, l_ll=kw.get("l_ll"))
            r, _ = run(mcx, rpm, vbus, "six", duty=1.0, adv_deg=kw.get("adv", 0.0), cycles=8)
            line.append(r["torque"])
        # the DC model of motor.py with and without its commutation-drop term
        for comm in (False, True):
            e = rpm / m.kv
            k_l = m.comm_drop(rpm, 1.0) if comm else 0.0
            i_dc = (vbus - e) / (m.rm + k_l)
            line.append(m.kt * i_dc)
        out.append(line)
        print(f"  {rpm} rpm: L~0 {line[1]:.4f}  L {line[2]:.4f}  adv15 {line[3]:.4f}  adv30 {line[4]:.4f}"
              f" | DC model {line[5]:.4f}, with drop {line[6]:.4f}")
    with open(M.RESULTS / "drive_fullduty.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["rpm", "q_L0", "q_L", "q_adv15", "q_adv30", "q_dc", "q_dc_drop"])
        for line in out:
            w.writerow([f"{x:.6g}" for x in line])
    # the propeller's torque at those speeds, to find where each curve meets it
    for rpm in (6000, 6500, 7000, 7500, 8000):
        print(f"  prop torque at {rpm}: {M.prop_torque(rpm)[0]:.4f} N m")


if __name__ == "__main__":
    main()
