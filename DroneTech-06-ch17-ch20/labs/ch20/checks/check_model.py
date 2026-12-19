"""Does the simulator obey physics? Seven checks you can trust before trusting its answers
(book Section 20.7). Run:  python labs/ch20/checks/check_model.py
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import rd2model as RD  # noqa: E402
from quadsim import model as MD, alloc, linear as L  # noqa: E402

OUT = RD.RESULTS / "checks.json"


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    return ok


def torque_free(P, w0, t_end, dt, method):
    """No gravity, no air, rotors stopped: a tumbling brick. Energy and angular momentum
    must stay constant. Returns times, rates, energy error and momentum error."""
    P = P.copy(k_t=0.0, k_q=0.0, c_z=0.0, c_h=0.0, cda=np.zeros(3), j_rotor=1e-12)
    x = MD.state0([0, 0, 0], P.n, w_rotor=0.0)
    x[10:13] = w0
    step = MD.rk4 if method == "rk4" else MD.euler
    g = MD.G_NED.copy()
    MD.G_NED[:] = 0.0
    try:
        ts, ws, e_err, h_err = [], [], [], []
        I = P.inertia
        e0 = 0.5 * w0 @ I @ w0
        h0 = np.linalg.norm(MD._dcm(x[6:10]) @ (I @ w0))
        k, t = 0, 0.0
        u = np.zeros(P.n)
        while t < t_end:
            w = x[10:13]
            if k % 10 == 0:
                ts.append(t)
                ws.append(w.copy())
                e_err.append(0.5 * w @ I @ w / e0 - 1)
                h_err.append(np.linalg.norm(MD._dcm(x[6:10]) @ (I @ w)) / h0 - 1)
            x = step(P, x, u, np.zeros(3), dt)
            t += dt
            k += 1
    finally:
        MD.G_NED[:] = g
    return np.array(ts), np.array(ws), np.array(e_err), np.array(h_err)


def main():
    P = MD.Params()
    res, ok = {}, True
    # 1. hover balance
    x0, u0 = L.trim_hover(P)
    d = MD.deriv(P, x0, u0)
    ok &= check("hover balance", np.abs(d).max() < 1e-9,
                f"duty {u0[0]:.4f}, rotor {x0[13] / RD.RPM2RAD:.0f} rpm, max |x'| {np.abs(d).max():.1e}")
    res["hover"] = dict(duty=u0[0], rpm=x0[13] / RD.RPM2RAD)
    # 2. motors off: free fall at g (air drag is tiny at first)
    d = MD.deriv(P, MD.state0([0, 0, -50], P.n, w_rotor=0.0), np.zeros(P.n))
    ok &= check("free fall", abs(d[5] - 9.807) < 1e-9, f"z'' = {d[5]:.4f} m/s^2")
    # 3. torque-free tumbling: RK4 keeps energy, Euler does not
    w0 = np.array([0.02, 8.0, 0.02])               # spin about the intermediate (pitch) axis
    for m, dt in (("rk4", 1e-3), ("euler", 1e-3), ("rk4", 1e-2)):
        t, w, ee, he = torque_free(P, w0, 20.0, dt, m)
        res[f"tumble_{m}_{dt}"] = dict(e_err=float(np.abs(ee).max()), h_err=float(np.abs(he).max()))
        print(f"       {m:5s} dt {dt:g}: energy error {np.abs(ee).max():.2e}, momentum {np.abs(he).max():.2e}")
    ok &= check("RK4 conserves energy", res["tumble_rk4_0.001"]["e_err"] < 1e-6,
                f"{res['tumble_rk4_0.001']['e_err']:.1e} after 20 s")
    # Dzhanibekov: the pitch spin must flip over again and again
    t, w, _, _ = torque_free(P, w0, 20.0, 1e-3, "rk4")
    flips = np.sum(np.diff(np.sign(w[:, 1])) != 0)
    ok &= check("intermediate-axis flips (Dzhanibekov)", flips >= 2, f"{flips} reversals of q in 20 s")
    res["dzhanibekov"] = dict(flips=int(flips), t=t.tolist(), w=w.tolist())
    # 4. motor time constant: simulated step vs the formula
    x = x0.copy()
    u = u0.copy()
    u[0] += 0.02
    ts, om = [], []
    for k in range(5000):                          # 1 s, long enough to settle (12 tau)
        if k % 5 == 0:
            ts.append(k * 2e-4)
            om.append(x[13])
        x = MD.rk4(P, x, u, np.zeros(3), 2e-4)
    om = np.array(om)
    tau_sim = np.interp(0.632, (om - om[0]) / (om[-1] - om[0]), ts)
    ok &= check("motor tau", abs(tau_sim / RD.TAU_MOTOR - 1) < 0.08,
                f"simulated {tau_sim * 1000:.1f} ms vs formula {RD.TAU_MOTOR * 1000:.1f} ms")
    res["tau"] = dict(sim=tau_sim, formula=RD.TAU_MOTOR)
    # 5. mixer: B B+ = I
    B = alloc.effectiveness(P.r, P.spin, P.k_q / P.k_t)
    e = np.abs(B @ alloc.pinv(B) - np.eye(4)).max()
    ok &= check("mixer inverse", e < 1e-12, f"|B B+ - I| = {e:.1e}")
    # 6. linear model: heave and roll damping against hand formulas
    A, _ = L.jacobians(P, x0, u0)
    zw_hand = -4 * RD.DTDV_HOVER / P.mass
    lp_hand = -4 * P.c_z * x0[13] * np.mean(P.r[:, 1] ** 2) / P.inertia[0, 0]
    ok &= check("heave damping", abs(A[5, 5] / zw_hand - 1) < 0.01, f"{A[5, 5]:.4f} vs {zw_hand:.4f} 1/s")
    ok &= check("roll damping (thrust part)", abs(A[9, 9] / lp_hand - 1) < 0.08,
                f"{A[9, 9]:.3f} vs {lp_hand:.3f} 1/s (rest: rotor drag at hub height)")
    res["damping"] = dict(zw=A[5, 5], zw_hand=zw_hand, lp=A[9, 9], lp_hand=lp_hand)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1, default=float))
    print("ALL PASS" if ok else "SOME CHECKS FAILED")
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
