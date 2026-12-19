"""Section 24.9: check the advanced controllers' building blocks.

Each check compares a piece of labs/ch24/rd2adv with an independent answer: a closed-form
formula, python-control, SciPy, NumPy or Chapter 20's simulator. Prints PASS/FAIL for each.
Run: python labs/ch24/check_tools.py      (about 10 seconds)
"""
import contextlib
import math
import os
import sys
from pathlib import Path

import control as ct
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import acl                                                     # noqa: E402
from rd2adv import direct as D, ftc as F, learn as L, outer as O, plant as PL, traj as TR  # noqa: E402

results = []


def check(name, ours, theirs, tol):
    ok = abs(ours - theirs) <= tol * max(1.0, abs(theirs))
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name:50s} ours {ours:12.6g}  check {theirs:12.6g}")


@contextlib.contextmanager
def quiet():                       # qpOASES prints a banner from C: hide fds 1 and 2
    sys.stdout.flush()
    saved = [os.dup(1), os.dup(2)]
    with open(os.devnull, "w") as dn:
        os.dup2(dn.fileno(), 1)
        os.dup2(dn.fileno(), 2)
        try:
            with contextlib.redirect_stdout(dn), contextlib.redirect_stderr(dn):   # CasADi's own
                yield
        finally:
            import ctypes
            ctypes.CDLL(None).fflush(None)
            os.dup2(saved[0], 1)
            os.dup2(saved[1], 2)
            for fd in saved:
                os.close(fd)


ident = acl.load("ident")
mh, mv = tuple(ident["horizontal"]["fit"]), tuple(ident["vertical"]["fit"])

# 1. LQR gain on the identified 5-state axis model: ours (SciPy CARE) vs python-control lqr
q = (4.0, 16.0, 4.0, 0.2, 0.05)
K = O.LQROuter.gain(*mh, q=q, r=1.0)
A, B = O.axis_model(*mh)
Ai = np.zeros((5, 5))
Ai[0, 1] = 1.0
Ai[1:, 1:] = A
Bi = np.vstack([[0.0], B])
Kc, _, _ = ct.lqr(Ai, Bi, np.diag(q), np.array([[1.0]]))
check("LQR gain (position) vs python-control lqr", K[1], float(Kc[0, 1]), 1e-6)

# 2. double integrator: K = [sqrt(q/r), sqrt(2 sqrt(q/r))] (closed form, Worked example 24.1)
A2 = np.array([[0.0, 1.0], [0.0, 0.0]])
B2 = np.array([[0.0], [1.0]])
K2, _, _ = ct.lqr(A2, B2, np.diag([16.0, 0.0]), np.array([[1.0]]))
check("double integrator K_v = sqrt(2 sqrt(q/r))", float(K2[0, 1]), math.sqrt(2 * 4.0), 1e-9)

# 3. LQR's guarantee: |1 + K (jwI - A)^-1 B| >= 1 at every frequency (Section 24.1)
w = np.logspace(-2, 3, 4000)
ret = [abs(1 + (K @ np.linalg.solve(1j * wi * np.eye(5) - Ai, Bi)).item()) for wi in w]
check("LQR return difference: min over w (>= 1)", min(min(ret), 1.0), 1.0, 1e-9)

# 4. MPC: with no limit active the QP answer equals the unconstrained solve -H^-1 g
tr = TR.FigureEight(a=10.0, period=14.0, h=10.0, ramp=4.0, t0=1.0)
with quiet():
    mpc = O.MPCOuter(mh, mv, traj=tr, N=20)
mpc.v_true = np.zeros(3)
p0, *_ = tr(0.0)
with quiet():
    U0 = mpc.plan(0.0, p0 + np.array([0.3, -0.2, 0.1]), np.zeros(3))
_, U, refs, _ = mpc.last_plan
g = []
for ax, (t1, t2, b) in enumerate(mpc.models):
    x0 = np.array([(p0 + [0.3, -0.2, 0.1])[ax], 0.0, 0.0, 0.0])
    r = np.concatenate([[rf[0][ax], rf[1][ax]] for rf in refs])
    uff = np.array([O.feedforward([np.asarray(c)[ax] for c in rf], t1, t2, b)[2] for rf in refs])
    free = mpc.Phi[ax] @ x0 - r
    g.append(mpc.Gam[ax].T @ mpc.Qs[ax] @ free - mpc.r * uff)
U_ls = -np.linalg.solve(mpc.H, np.concatenate(g)).reshape(3, -1)
check("MPC first move (north) vs -H^-1 g", U[0, 0], U_ls[0, 0], 1e-6)

# 5. flat feed-forward: the model driven by u_ff follows the path (max error, m)
A4, B4 = O.axis_model(*mh)
Ad, Bd = O.c2d(A4, B4, 0.001)
ref0 = [np.asarray(c)[0] for c in tr(0.0)]
a1, a2, _ = O.feedforward(ref0, *mh)
x = np.array([ref0[0], ref0[1], a1, a2])
err = 0.0
for k in range(12000):
    t = k * 0.001
    u = O.feedforward([np.asarray(c)[0] for c in tr(t)], *mh)[2]
    x = Ad @ x + Bd[:, 0] * u
    err = max(err, abs(x[0] - tr(t + 0.001)[0][0]))
check("flat feed-forward: model tracks the path (max m)", err, 0.0, 0.005)

# 6. rot_from_thrust: body -z along the force, heading as asked
Fv = np.array([3.0, -2.0, -18.0])
Rd = D.rot_from_thrust(Fv, math.radians(40))
check("R_d (0,0,-1) along the force (cosine)", float(Rd @ [0, 0, -1.0] @ Fv / np.linalg.norm(Fv)), 1.0, 1e-12)

# 7. Lee's attitude error = rotation vector for a small error (SciPy)
r1 = Rotation.from_euler("xyz", [0.02, -0.03, 0.05])
r0 = Rotation.from_euler("xyz", [0.1, 0.2, 0.3])
Rb, Rdes = (r0 * r1).as_matrix(), r0.as_matrix()
eR = 0.5 * D.vee(Rdes.T @ Rb - Rb.T @ Rdes)
check("Lee e_R vs SciPy rotvec (small angle)", eR[2], (r1).as_rotvec()[2], 2e-3)

# 8. mixer: hex with motor 1 out still makes exactly the asked thrust and moments
r6, s6 = PL.hex_frame()
mx = PL.Mixer(r6, s6)
mx.ok[0] = 0.0
dem = np.array([21.1, 0.3, -0.2, 0.0])
f = mx.allocate(dem[0], dem[1:])
check("hex allocation, motor 1 out: |B f - demand|", float(np.abs(mx.B @ f - dem).max()), 0.0, 1e-6)

# 9-10. ACAI's sign agrees with a linear program: can it hover with zero yaw at all?
def hover_feasible(Bm, f_max, G):
    res = linprog(np.zeros(Bm.shape[1]), A_eq=Bm, b_eq=G, bounds=[(0, f_max)] * Bm.shape[1], method="highs")
    return res.status == 0


quad = PL.Mixer(PL.R_HUB, PL.SPIN)
G4 = np.array([PL.MASS * PL.G, 0, 0, 0])
a4 = F.acai(quad.B[:, 1:], quad.f_max, G4)
check("quad, rotor 1 out: ACAI < 0 and LP infeasible", float((a4 < 0) == (not hover_feasible(quad.B[:, 1:], quad.f_max, G4))), 1.0, 0)
s_pp = np.array([1.0, 1.0, -1.0, -1.0, 1.0, -1.0])
hb = PL.Mixer(r6, s_pp)
G6 = np.array([2.15 * PL.G, 0, 0, 0])
a6 = F.acai(hb.B[:, 1:], hb.f_max, G6)
check("PPNNPN hex, rotor 1 out: ACAI > 0 and LP feasible", float((a6 > 0) == hover_feasible(hb.B[:, 1:], hb.f_max, G6)), 1.0, 0)

# 11. the drag model against Chapter 20's simulator: 5 m/s sideways at hover rpm
P = acl.MD.Params()
xs = acl.MD.state0([0, 0, -10.0])
xs[3:6] = [5.0, 0.0, 0.0]
Fsim = acl.MD.forces(P, xs, np.full(4, PL.RD.U_HOVER))["F"][0]
check("drag model vs simulator at 5 m/s (N)", float(D.DragModel().force([5.0, 0, 0])[0]), float(Fsim), 0.03)

# 12. physics-shaped least squares recovers the drag it was given
rng = np.random.default_rng(1)
V = rng.uniform(-6, 6, (400, 3)) * [1, 1, 0.3]
Dm = np.array([D.DragModel().force(v) for v in V])
fit = L.PhysDrag().fit(V, Dm).describe()
check("drag fit: mu (1/s)", fit["mu"], PL.RD.MU_ROTOR, 1e-6)

# 13. spinning equilibrium: Chapter 20's full model says no angular acceleration there
Pf = acl.MD.Params()
Pf.motor_ok[0] = 0.0
eq = F.equilibrium(0.6, Pf)
Fb, Mb, hb_, _ = F.moments_steady(Pf, eq["w"], eq["om"])
wdot = np.linalg.solve(Pf.inertia, Mb - np.cross(eq["w"], Pf.inertia @ eq["w"] + hb_))
check("spin equilibrium: |angular acceleration| (rad/s^2)", float(np.linalg.norm(wdot)), 0.0, 1e-6)

print(f"\n{sum(results)} of {len(results)} checks pass")
sys.exit(0 if all(results) else 1)
