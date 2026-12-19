"""Lab 18.2, part 1: magnetometer calibration by ellipsoid fitting (Chapter 18).

  python3 labs/ch18/mag/ellipsoid.py                    # simulated RD-2 compass
  python3 labs/ch18/mag/ellipsoid.py --sitl             # after sitl_magcal.py
  python3 labs/ch18/mag/ellipsoid.py --phone mag.csv    # your phone (phyphox)

A magnetometer turned in every direction should trace a sphere of radius |B|
centred on zero.  On a drone it traces an *ellipsoid* centred elsewhere:

    m = S B_body + o + noise
    o   hard iron: magnets and magnetised steel that move with the drone
    S   soft iron (and scale/cross-axis errors): iron that bends the field

Calibration finds o and W = S^-1, so that  W (m - o)  is the true field.
Chapter 4 fitted only the centre (a sphere).  Here: three fits on the same
readings, all written from scratch, then the heading error each leaves.

  sphere      4 unknowns, linear least squares (Chapter 4)
  algebraic   9 unknowns: a general quadric surface by linear least squares
  geometric   9 unknowns: | W (m - o) | = |B| by Levenberg-Marquardt, started
              from the algebraic answer (what ArduPilot's calibrator does)

Simulated RD-2: Delhi's field (ArduPilot's IGRF tables), hard and soft iron
chosen to be typical of a compass near a GNSS mast's steel screws.
"""
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import sqrtm
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
sys.path.insert(0, str(LAB))
sys.path.insert(0, str(ROOT / "labs" / "ch04" / "lsq"))
import sensors as S                       # noqa: E402
import earth_field as EF                  # noqa: E402

TABLES = ROOT / "tools" / "sitl" / "ardupilot" / "libraries" / "AP_Declination" / "tables.cpp"
RES = LAB / "results"

O_TRUE = np.array([-110.0, 65.0, 180.0])                 # mGauss
S_TRUE = np.array([[1.06, 0.04, -0.02],
                   [0.04, 0.94, 0.03],
                   [-0.02, 0.03, 1.01]])
NOISE = 3.0                                              # mGauss, 1 sigma


def delhi_field():
    t = EF.load_tables(str(TABLES))
    F, D, I = EF.field(S.HOME["lat"], S.HOME["lon"], t)
    return EF.field_ned(F, D, I) * 1000.0, F * 1000.0, D, I   # mGauss


def readings(b_ned, rots, o=O_TRUE, s=S_TRUE, noise=NOISE, seed=5):
    rng = np.random.default_rng(seed)
    body = rots.inv().apply(b_ned)                      # field seen in body axes
    return body @ s.T + o + noise * rng.standard_normal(body.shape)


def fit_sphere(m):
    A = np.column_stack((2 * m, np.ones(len(m))))
    y = (m * m).sum(1)
    th = np.linalg.lstsq(A, y, rcond=None)[0]
    o = th[:3]
    r = np.sqrt(th[3] + o @ o)
    return o, np.eye(3), r


def fit_algebraic(m, radius):
    """a x2 + b y2 + c z2 + 2f yz + 2g xz + 2h xy + 2p x + 2q y + 2r z = 1."""
    x, y, z = m.T
    D = np.column_stack((x * x, y * y, z * z, 2 * y * z, 2 * x * z, 2 * x * y,
                         2 * x, 2 * y, 2 * z))
    v = np.linalg.lstsq(D, np.ones(len(m)), rcond=None)[0]
    A = np.array([[v[0], v[5], v[4]], [v[5], v[1], v[3]], [v[4], v[3], v[2]]])
    o = -np.linalg.solve(A, v[6:9])
    k = 1.0 + o @ A @ o
    W = np.real(sqrtm(A / k)) * radius
    return o, W, radius


def sym(p):
    return np.array([[p[0], p[3], p[4]], [p[3], p[1], p[5]], [p[4], p[5], p[2]]])


def fit_geometric(m, radius, o0, W0):
    def res(p):
        return np.linalg.norm((m - p[:3]) @ sym(p[3:]).T, axis=1) - radius
    p0 = np.concatenate((o0, [W0[0, 0], W0[1, 1], W0[2, 2], W0[0, 1], W0[0, 2], W0[1, 2]]))
    sol = least_squares(res, p0, method="lm")
    return sol.x[:3], sym(sol.x[3:]), radius


def fitness(m, o, W, radius):
    return float(np.sqrt(np.mean((np.linalg.norm((m - o) @ W.T, axis=1) - radius) ** 2)))


def heading_errors(b_ned, o, W, s=S_TRUE, o_true=O_TRUE):
    """Level drone turned through 360 deg: heading from the corrected field
    minus the true heading (no noise)."""
    yaw = np.radians(np.arange(0, 360, 1.0))
    rots = Rot.from_euler("z", yaw[:, None])
    m = readings(b_ned, rots, o_true, s, noise=0.0)
    c = (m - o) @ W.T
    head = np.arctan2(-c[:, 1], c[:, 0])                 # level: heading from x, y
    true = yaw - np.arctan2(b_ned[1], b_ned[0])
    err = np.degrees(np.angle(np.exp(1j * (head - true))))
    return float(np.max(np.abs(err)))


def run(label, m, b_ned, radius, lines):
    o_s, W_s, r_s = fit_sphere(m)
    o_a, W_a, _ = fit_algebraic(m, radius)
    o_g, W_g, _ = fit_geometric(m, radius, o_a, W_a)
    lines.append(f"{label}: {len(m)} readings")
    W_true = np.linalg.inv(S_TRUE)
    for name, o, W in (("none", np.zeros(3), np.eye(3)), ("sphere", o_s, W_s * radius / r_s),
                       ("algebraic", o_a, W_a), ("geometric", o_g, W_g)):
        lines.append(f"  {name:9s} offset {np.round(o, 1)}  fitness {fitness(m, o, W, radius):6.1f} mG"
                     f"  heading error {heading_errors(b_ned, o, W):5.1f} deg"
                     f"  |W - W_true| {np.abs(W - W_true).max():.3f}")
    return o_g, W_g


K_MOT = np.array([0.9, -0.4, 1.5])                       # mG per amp at the compass (ASSUMED)


def motor_interference(b_ned, amps, k=K_MOT, residual=0.1):
    """Heading error of a level drone pointing north, against battery current,
    without and with ArduPilot-style per-amp compensation (COMPASS_MOTCT 2,
    COMPASS_MOT_X/Y/Z) that leaves `residual` of the effect."""
    out = []
    for i in amps:
        for frac in (1.0, residual):
            m = b_ned + frac * k * i                     # body = NED when level, north
            out.append((i, frac, np.degrees(np.arctan2(-m[1], m[0]) - np.arctan2(-b_ned[1], b_ned[0]))))
    return out


def compare_sitl():
    """Fit the raw readings recorded by sitl_magcal.py and compare with
    ArduPilot's own answer.  ArduPilot's convention: corrected = W (raw + ofs),
    so its offset is minus ours."""
    d = np.genfromtxt(RES / "sitl_mag_raw.csv", delimiter=",", names=True)
    m_all = np.column_stack((d["x_mG"], d["y_mG"], d["z_mG"]))
    b_ned, F, D, I = delhi_field()
    m = m_all[np.abs(m_all).sum(1) > 0]                 # drop 'no data yet' zeros
    n_zero = len(m_all) - len(m)
    o_a, W_a, _ = fit_algebraic(m, F)
    o_g, W_g, _ = fit_geometric(m, F, o_a, W_a)
    first = fitness(m, o_g, W_g, F)
    # robust step: drop readings far off the fitted surface, then fit again
    r = np.linalg.norm((m - o_g) @ W_g.T, axis=1) - F
    sig = 1.4826 * np.median(np.abs(r))                 # robust sigma (MAD)
    keep = np.abs(r) < 5 * sig
    m2 = m[keep]
    o_a, W_a, _ = fit_algebraic(m2, F)
    o_g, W_g, _ = fit_geometric(m2, F, o_a, W_a)
    rep = (RES / "sitl_mag_report.txt").read_text()
    lines = [f"Book's fit of the raw SITL readings (radius fixed at {F:.0f} mG):",
             f"  {len(m_all)} readings, {n_zero} all-zero dropped; first fit fitness {first:.2f} mG",
             f"  {np.count_nonzero(~keep)} readings more than 5 robust sigma ({5 * sig:.1f} mG) "
             f"off the surface dropped, {len(m2)} kept",
             f"  ofs     {np.round(-o_g, 2)}   fitness {fitness(m2, o_g, W_g, F):.2f} mG",
             f"  diag    {np.round(np.diag(W_g), 4)}",
             f"  offdiag {np.round([W_g[0, 1], W_g[0, 2], W_g[1, 2]], 4)}",
             "", "ArduPilot's report (results/sitl_mag_report.txt):", rep]
    txt = "\n".join(lines)
    (RES / "mag_sitl_compare.txt").write_text(txt)
    print(txt)


def phone(path):
    """phyphox 'Magnetometer' CSV (Time (s), x, y, z in uT), recorded while the
    phone is turned slowly in every direction for about a minute."""
    import csv
    rows = list(csv.reader(open(path)))
    m = np.array([[float(v) for v in r[1:4]] for r in rows[1:] if len(r) >= 4]) * 10.0  # mG
    b_ned, F, D, I = delhi_field()
    o_a, W_a, _ = fit_algebraic(m, F)
    o_g, W_g, _ = fit_geometric(m, F, o_a, W_a)
    o_s, W_s, r_s = fit_sphere(m)
    print(f"{len(m)} readings; field radius fixed at {F:.0f} mG (Delhi: edit HOME in sensors.py)")
    print(f"sphere fit: offset {np.round(o_s, 1)} mG, radius {r_s:.0f} mG, "
          f"fitness {fitness(m, o_s, W_s * F / r_s, F):.1f} mG")
    print(f"ellipsoid fit: offset {np.round(o_g, 1)} mG, fitness {fitness(m, o_g, W_g, F):.1f} mG")
    print(f"W =\n{np.round(W_g, 4)}")


def main():
    if "--sitl" in sys.argv:
        compare_sitl()
        return
    if "--phone" in sys.argv:
        phone(sys.argv[sys.argv.index("--phone") + 1])
        return
    RES.mkdir(exist_ok=True)
    b_ned, F, D, I = delhi_field()
    lines = [f"Delhi field (ArduPilot IGRF tables): {F:.0f} mG, declination {D:.2f} deg, "
             f"inclination {I:.2f} deg, NED {np.round(b_ned, 1)} mG",
             f"Truth: hard iron {O_TRUE} mG; soft iron S =", f"{S_TRUE}",
             f"W_true = S^-1 =", f"{np.round(np.linalg.inv(S_TRUE), 4)}", ""]
    rng = np.random.default_rng(11)
    full = Rot.random(400, random_state=rng)             # the "calibration dance"
    m_full = readings(b_ned, full)
    o_g, W_g = run("All attitudes (dance)", m_full, b_ned, F, lines)
    lines.append(f"  geometric W =\n{np.round(W_g, 4)}")
    lines.append("")
    yaw_only = Rot.from_euler("z", rng.uniform(0, 2 * np.pi, (400, 1)))
    m_yaw = readings(b_ned, yaw_only)
    # with only level turns the ellipsoid is not determined: show the sphere fit
    o_s, _, r_s = fit_sphere(m_yaw)
    D_cond = np.linalg.cond(np.column_stack((m_yaw ** 2, 2 * m_yaw)))
    lines.append(f"Level yaw turns only: sphere offset {np.round(o_s, 1)} (true {O_TRUE}), "
                 f"radius {r_s:.0f} mG (true {F:.0f}); quadric fit condition number {D_cond:.1e}")
    np.savetxt(RES / "mag_dance.csv", np.column_stack((m_full, (m_full - o_g) @ W_g.T)),
               delimiter=",", header="raw_x,raw_y,raw_z,cal_x,cal_y,cal_z", comments="",
               fmt="%.2f")
    lines.append("")
    lines.append(f"Motor current: {K_MOT} mG per amp at the compass (ASSUMED), drone level, north:")
    res = motor_interference(b_ned, (10, 20, 34, 40))
    for a in (10, 20, 34, 40):
        e = [r[2] for r in res if r[0] == a]
        lines.append(f"  {a:2d} A: heading error {e[0]:+5.2f} deg uncompensated, "
                     f"{e[1]:+5.2f} deg with 90 % compensated")
    txt = "\n".join(lines)
    (RES / "mag_ellipsoid.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
