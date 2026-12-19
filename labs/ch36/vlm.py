"""A vortex-lattice method (VLM) for thin lifting surfaces, written for Chapter 36.

Each surface is cut into panels. On every panel sits a horseshoe vortex: a bound
segment along the panel's quarter-chord line and two trailing legs running
downstream. The strengths are chosen so that the air does not flow through any
panel at its three-quarter-chord control point; then the Kutta-Joukowski law
F = rho Gamma (V x l) on every bound segment gives the forces and moments.

Axes: x backwards (with the free stream), y to the right, z up, metres. Camber is
represented by tilting each strip's panels by its zero-lift angle (a flat plate at
the same lift); the airfoil's own moment C_m,ac is added strip by strip. Control
surfaces tilt the panels behind the hinge. Everything is inviscid: no stall, no
skin friction (those come from Chapters 6 and 8).
"""
import math

import numpy as np

RHO = 1.225


def _rot(v, axis, ang):
    """Rotate vectors v (..., 3) about unit axis (..., 3) by ang (rad), Rodrigues."""
    c, s = np.cos(ang)[..., None], np.sin(ang)[..., None]
    return v * c + np.cross(axis, v) * s + axis * np.sum(axis * v, -1, keepdims=True) * (1 - c)


class Surface:
    """A lifting surface from a list of sections, each (x, y, z of the leading edge,
    chord, incidence deg). mirror=True adds the mirror image in y. vertical=True for a
    fin (its normal points along +y). controls: list of (name, y_or_z from, to, hinge
    fraction of chord, anti); anti=True deflects the left half the other way (ailerons).
    A positive deflection turns the trailing edge down (horizontal surfaces, right half
    for ailerons) or to the right (fins)."""

    def __init__(self, name, sections, n_span=12, n_chord=4, mirror=True, vertical=False,
                 alpha0_deg=0.0, cm_ac=0.0, controls=()):
        self.name, self.sections, self.ns, self.nc = name, sections, n_span, n_chord
        self.mirror, self.vertical, self.alpha0 = mirror, vertical, math.radians(alpha0_deg)
        self.cm_ac, self.controls = cm_ac, controls

    def panels(self):
        out = []
        halves = [1, -1] if self.mirror else [1]
        for side in halves:
            for (le0, c0, i0), (le1, c1, i1) in zip(self.sections[:-1], self.sections[1:]):
                le0, le1 = np.array(le0, float), np.array(le1, float)
                if side < 0:
                    le0, le1 = le0 * [1, -1, 1], le1 * [1, -1, 1]
                # cosine spacing in span, uniform in chord
                t = 0.5 * (1 - np.cos(np.linspace(0, math.pi, self.ns + 1)))
                for j in range(self.ns):
                    for k in range(self.nc):
                        out.append(self._panel(side, le0, le1, c0, c1, i0, i1, t[j], t[j + 1], k))
        return out

    def _panel(self, side, le0, le1, c0, c1, i0, i1, ta, tb, k):
        def pt(t, f):
            le = le0 + (le1 - le0) * t
            ch = c0 + (c1 - c0) * t
            return le + np.array([f * ch, 0.0, 0.0])
        f0, f1 = k / self.nc, (k + 1) / self.nc
        A, B = pt(ta, f0), pt(tb, f0)                     # leading corners (inner, outer)
        D, Cc = pt(ta, f1), pt(tb, f1)                    # trailing corners
        if side < 0:                                      # keep bound vortex running +y
            A, B, D, Cc = B, A, Cc, D
        P1, P2 = A + 0.25 * (D - A), B + 0.25 * (Cc - B)  # quarter-chord bound vortex
        CP = 0.5 * (A + B) + 0.75 * (0.5 * (D + Cc) - 0.5 * (A + B))
        n = np.cross(Cc - A, B - D)
        n /= np.linalg.norm(n)
        if self.vertical:
            n = n if n[1] >= 0 else -n
            axis = np.array([0.0, 0.0, 1.0])
        else:
            n = n if n[2] >= 0 else -n
            s = B - A
            axis = s / np.linalg.norm(s)                  # spanwise, towards +y
        tm = 0.5 * (ta + tb)
        inc = math.radians(i0 + (i1 - i0) * tm) - self.alpha0
        span_pos = abs(0.5 * (A + B)[2 if self.vertical else 1])
        chord = (c0 + (c1 - c0) * tm)
        frac = (k + 0.5) / self.nc
        ctl = []
        for name, a, b, hinge, anti in self.controls:
            if a <= span_pos <= b and frac > hinge:
                ctl.append((name, -1.0 if (anti and side < 0) else 1.0))
        return dict(surf=self.name, P1=P1, P2=P2, CP=CP, n=n, axis=axis, inc=inc, ctl=ctl,
                    chord=chord, ds=np.linalg.norm((P2 - P1) - np.dot(P2 - P1, [1, 0, 0]) *
                                                   np.array([1, 0, 0])),
                    cm_ac=self.cm_ac if k == 0 else 0.0, mid=0.5 * (P1 + P2))


def _seg(P, A, B, core=1e-6):
    """Velocity at points P (N,1,3) from unit-strength segments A->B (1,M,3)."""
    r1, r2 = P - A, P - B
    cr = np.cross(r1, r2)                               # r1 x r2
    cr2 = np.sum(cr * cr, -1)
    n1 = np.maximum(np.linalg.norm(r1, axis=-1), core)[..., None]
    n2 = np.maximum(np.linalg.norm(r2, axis=-1), core)[..., None]
    r0 = B - A
    dot = np.sum(r0 * (r1 / n1 - r2 / n2), -1)          # r0 . (r1/|r1| - r2/|r2|)
    near = cr2 <= core * core * np.sum(r0 * r0, -1)     # on the line itself: no speed
    k = np.where(near, 0.0, dot / (4 * math.pi * np.maximum(cr2, 1e-30)))
    return cr * k[..., None]


def influence(P, P1, P2, far=1000.0):
    """Velocity at P (N,3) from unit horseshoes with bound segments P1->P2 (M,3)."""
    P = P[:, None, :]
    A, B = P1[None], P2[None]
    Af, Bf = A + [far, 0, 0], B + [far, 0, 0]
    return _seg(P, Af, A) + _seg(P, A, B) + _seg(P, B, Bf)


class Aircraft:
    def __init__(self, surfaces, s_ref, c_ref, b_ref, x_ref):
        self.surfaces, self.S, self.c, self.b = surfaces, s_ref, c_ref, b_ref
        self.xref = np.array(x_ref, float)
        pans = [p for s in surfaces for p in s.panels()]
        self.p = pans
        g = lambda k: np.array([q[k] for q in pans])
        self.P1, self.P2, self.CP, self.N0 = g("P1"), g("P2"), g("CP"), g("n")
        self.AX, self.INC, self.MID = g("axis"), np.array([q["inc"] for q in pans]), g("mid")
        self.CH, self.DS = g("chord"), g("ds")
        self.CMAC = np.array([q["cm_ac"] for q in pans])
        self.AIC_v = influence(self.CP, self.P1, self.P2)          # (N, N, 3)
        self.MID_v = influence(self.MID, self.P1, self.P2)

    def normals(self, deflect=None):
        """Panel normals with incidence/camber tilt and control deflections (rad)."""
        ang = self.INC.copy()
        for i, q in enumerate(self.p):
            for name, sign in q["ctl"]:
                ang[i] += sign * (deflect or {}).get(name, 0.0)
        return _rot(self.N0, self.AX, ang)

    def solve(self, alpha=0.0, beta=0.0, p=0.0, q=0.0, r=0.0, V=1.0, deflect=None, cg=None):
        """alpha, beta in rad; p, q, r body rates (rad/s, standard body axes: roll right
        wing down, pitch nose up, yaw nose right). Returns coefficients in body axes."""
        cg = self.xref if cg is None else np.array(cg, float)
        U = V * np.array([math.cos(alpha) * math.cos(beta), -math.sin(beta),
                          math.sin(alpha) * math.cos(beta)])
        w = np.array([-p, q, -r])                                  # rates in our axes
        n = self.normals(deflect)
        v_cp = U - np.cross(w, self.CP - cg)
        A = np.einsum("ijk,ik->ij", self.AIC_v, n)
        gam = np.linalg.solve(A, -np.sum(v_cp * n, 1))
        v_mid = U - np.cross(w, self.MID - cg) + np.einsum("ijk,j->ik", self.MID_v, gam)
        L = self.P2 - self.P1
        F = RHO * gam[:, None] * np.cross(v_mid, L)
        qd = 0.5 * RHO * V * V
        M = np.cross(self.MID - cg, F)
        # airfoil moment of each strip (counted once, on its leading panel), nose-down
        # about +y for the wing; vertical surfaces carry none
        M[:, 1] += qd * self.CH ** 2 * self.DS * self.CMAC
        Ft, Mt = F.sum(0), M.sum(0)
        # our axes (x aft, y right, z up) -> body axes (x fwd, y right, z down)
        Fb = np.array([-Ft[0], Ft[1], -Ft[2]])
        Mb = np.array([-Mt[0], Mt[1], -Mt[2]])
        ca, sa = math.cos(alpha), math.sin(alpha)
        lift = Ft[2] * ca - Ft[0] * sa
        drag = Ft[0] * ca + Ft[2] * sa
        qS = qd * self.S
        return dict(CL=lift / qS, CDi=drag / qS, CY=Fb[1] / qS, Cl=Mb[0] / (qS * self.b),
                    Cm=Mb[1] / (qS * self.c), Cn=Mb[2] / (qS * self.b), gamma=gam, F=F)

    def strip_cl(self, res, surf, V=1.0):
        """Spanwise section lift coefficient of one surface: (y, cl) per strip."""
        idx = [i for i, q in enumerate(self.p) if q["surf"] == surf]
        ys = np.round(self.MID[idx, 1], 6)
        out = {}
        for i, y in zip(idx, ys):
            out.setdefault(y, [0.0, self.CH[i], self.DS[i]])
            out[y][0] += res["F"][i, 2]
        qd = 0.5 * RHO * V * V
        y = np.array(sorted(out))
        clv = np.array([out[k][0] / (qd * out[k][1] * out[k][2]) for k in y])
        return y, clv
