"""Section 21.4: stability and the root locus on RD-2's roll axis.

Three loops, each closed with one gain K, and the roots of 1 + K G(s) = 0 traced as K grows:
  (a) angle-only P: L = K phi_err, plant phi/L = 1 / (J s (s + a)(tau s + 1)).
      Routh says it goes unstable above K = J a (1 + a tau) / tau (Worked example 21.8).
  (b) the cascade: angle P k on the closed rate loop (the design of Section 21.5).
  (c) the rig with its pivot 20 mm below the CG (an inverted pendulum, the stick on a palm):
      angle-only P can never hold it; the cascade can (Worked example 21.9).
Run: python labs/ch21/locus/root_locus.py  -> results/locus.json, results/locus.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import ctl  # noqa: E402


def locus(num, den, gains):
    """Roots of den(s) + K num(s) for each K, sorted into continuous branches."""
    n = len(den) - 1
    out = np.empty((len(gains), n), dtype=complex)
    prev = None
    for i, k in enumerate(gains):
        r = np.roots(np.polyadd(den, k * np.asarray(num)))
        if prev is not None:                      # match each root to the nearest previous
            order = []
            left = list(range(n))
            for p in prev:
                j = min(left, key=lambda m: abs(r[m] - p))
                order.append(j)
                left.remove(j)
            r = r[order]
        out[i] = r
        prev = r
    return out


def crossing(num, den, k_lo=1e-6, k_hi=1e6):
    """Smallest K > 0 at which a root crosses into the right half-plane (bisection)."""
    def unstable(k):
        return np.roots(np.polyadd(den, k * np.asarray(num))).real.max() > 0
    if unstable(k_lo):
        return 0.0
    if not unstable(k_hi):
        return math.inf
    for _ in range(200):
        k_mid = math.sqrt(k_lo * k_hi)
        k_lo, k_hi = (k_mid, k_hi) if not unstable(k_mid) else (k_lo, k_mid)
    return k_hi


def pade1(T):
    """First-order Pade approximation of exp(-sT): (1 - sT/2) / (1 + sT/2)."""
    return np.array([-T / 2, 1.0]), np.array([T / 2, 1.0])


def cascade_angle_plant(mgd=0.0, j=ctl.J):
    """phi / p_sp with the rate loop closed (PI on error, D on measurement, gyro filter,
    loop delay as Pade), so that the angle P sees G_a(s) = T_rate(s) / s. Written out by hand
    so no common factor is left in numerator and denominator:
        T = Cpi D P / (1 + Cfb D P F),  Cpi = (kp s + ki)/s,  Cfb = nC / (s (s + wd))
          = (kp s + ki)(s + wd) nD nP dF / (s (s + wd) dD dP dF + nC nD nP nF)"""
    g = ctl.GAINS
    nP, dP = ctl.plant_rate(j=j, mgd=mgd)
    nF, dF = ctl.butter2(g["gyro_hz"])
    nD, dD = pade1(ctl.loop_delay())
    nC, dC = ctl.pid(g["kp"], g["ki"], g["kd"], g["d_hz"])      # dC = s (s + wd)
    wd = 2 * math.pi * g["d_hz"]
    num = np.polymul(np.polymul(np.polymul([g["kp"], g["ki"]], [1.0, wd]),
                                np.polymul(nD, nP)), dF)
    den = np.polyadd(np.polymul(np.polymul(dC, dD), np.polymul(dP, dF)),
                     np.polymul(np.polymul(nC, nD), np.polymul(nP, nF)))
    num = np.trim_zeros(num, "f")
    if abs(num[-1]) < 1e-12 * np.abs(num).max():                 # num has a factor s: cancel it
        return num[:-1], den
    return num, np.polymul(den, [1.0, 0.0])                      # / s: rate -> angle


def main():
    J, a, tau = ctl.J, ctl.A_DAMP, ctl.TAU_M
    res, arrs = {}, {}
    # (a) angle-only P on the bare plant
    num_a = np.array([1.0 / J])
    den_a = np.polymul([1.0, a, 0.0], [tau, 1.0])
    k_routh = J * a * (1 + a * tau) / tau
    w_osc = math.sqrt(a / tau)
    res["angle_only"] = dict(k_routh=k_routh, k_numeric=crossing(num_a, den_a), w_osc=w_osc,
                             period_s=2 * math.pi / w_osc,
                             cascade_stiffness=ctl.GAINS["kp"] * ctl.GAINS["k_ang"])
    ka = np.logspace(-4, 1.3, 1500)
    arrs["a_k"], arrs["a_roots"] = ka, locus(num_a, den_a, ka)
    # (b) cascade: angle P on the closed rate loop
    num_b, den_b = cascade_angle_plant()
    kb = np.logspace(-2, 2.3, 1500)
    arrs["b_k"], arrs["b_roots"] = kb, locus(num_b, den_b, kb)
    k_ang = ctl.GAINS["k_ang"]
    rb = np.roots(np.polyadd(den_b, k_ang * num_b))
    dom = sorted(rb, key=lambda z: abs(z))[:5]
    res["cascade"] = dict(k_max=crossing(num_b, den_b),
                          roots_at_design=[[float(z.real), float(z.imag)] for z in dom],
                          open_loop_poles=[[float(z.real), float(z.imag)] for z in
                                           sorted(np.roots(den_b), key=lambda z: abs(z))[:4]])
    # (c) pivot 20 mm below the CG
    d = 0.020
    jp = J + ctl.RD.MASS * d * d
    mgd = ctl.M_G * d
    c = mgd / jp
    den_c = np.polymul([1.0, ctl.B_ROT / jp, -c], [tau, 1.0])
    num_c = np.array([1.0 / jp])
    res["pendulum"] = dict(d=d, j_pivot=jp, mgd=mgd, pole=math.sqrt(c),
                           pole_damped=(-ctl.B_ROT / jp + math.sqrt((ctl.B_ROT / jp) ** 2 + 4 * c)) / 2,
                           k_min=mgd,
                           s1_coeff=ctl.B_ROT / jp - c * tau,
                           p_only_stable=bool(crossing(num_c, den_c) == 0.0 and False))
    kc = np.logspace(-3, 1.3, 1500)
    arrs["c_k"], arrs["c_roots"] = kc, locus(num_c, den_c, kc)
    stable_any = any(np.roots(np.polyadd(den_c, k * num_c)).real.max() < 0 for k in kc)
    res["pendulum"]["p_only_ever_stable"] = bool(stable_any)
    num_d, den_d = cascade_angle_plant(mgd=mgd, j=jp)
    kd = np.logspace(-2, 2.3, 1500)
    arrs["d_k"], arrs["d_roots"] = kd, locus(num_d, den_d, kd)
    ok = [k for k in kd if np.roots(np.polyadd(den_d, k * num_d)).real.max() < 0]
    res["pendulum"]["cascade_k_range"] = [float(min(ok)), float(max(ok))] if ok else None
    ctl.RESULTS.mkdir(exist_ok=True)
    np.savez_compressed(ctl.RESULTS / "locus.npz", **arrs)
    (ctl.RESULTS / "locus.json").write_text(json.dumps(res, indent=1))
    r = res["angle_only"]
    print(f"(a) angle-only P: unstable above K = {r['k_routh']:.4f} N m/rad (numeric"
          f" {r['k_numeric']:.4f}); oscillates at {r['w_osc']:.2f} rad/s, period"
          f" {r['period_s']:.2f} s; the cascade's stiffness is {r['cascade_stiffness']:.2f}")
    r = res["cascade"]
    print(f"(b) cascade: angle P unstable above {r['k_max']:.1f}; dominant roots at k = 4.5:",
          np.round([complex(*z) for z in r["roots_at_design"]], 2))
    r = res["pendulum"]
    print(f"(c) pivot {d * 1000:.0f} mm below CG: J_p {r['j_pivot']:.5f}, mgd {r['mgd']:.4f} N m,"
          f" falls with pole {r['pole_damped']:.2f} 1/s (undamped {r['pole']:.2f});"
          f" s coefficient {r['s1_coeff']:.3f} -> P only ever stable: {r['p_only_ever_stable']};"
          f" cascade stable for k in {np.round(r['cascade_k_range'], 2)}")


if __name__ == "__main__":
    main()
