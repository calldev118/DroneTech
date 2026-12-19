"""RD-2 arm options: stiffness, stress, mass, natural frequency and crash energy (Sections 9.2, 9.5).

Each arm is a cantilever: clamped at the edge of the centre plates, motor and propeller at the
tip. Load cases:
  hover        4.32 N up at the tip (the arm's own weight is ignored: about 1 % of the thrust)
  full thrust  8.64 N up at the tip (thrust-to-weight 2)
  yaw torque   Q = c * T acts about the motor's vertical axis: it bends the arm sideways
               (a constant moment along it) and turns the motor by Q L / (E I) about the vertical;
               it does not twist the arm about its own axis (corrected in Ch 10)
Vibration: first bending mode of a cantilever with a tip mass (Rayleigh: tip + 0.236 x beam
mass), compared with RD-2's once-per-revolution band 83-114 Hz and blade-pass band 166-228 Hz.

Run:  python labs/ch09/structures/arm.py
"""
import math
import sys
import pathlib

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import materials as M  # noqa: E402

L = M.RD2_ARM_L                 # 0.185 m free length
TUBE_LEN = 0.215                # tube cut length: free length + 30 mm inside the clamp
FITTINGS = 0.014                # motor mount + clamp share, kg (printed PA-CF, Ch 10 refines)
BUDGET = M.RD2_ARM_BUDGET       # 42.5 g per arm (Ch 1 mass budget)
CLAMP = 0.85                    # a real clamp is not rigid: allow 15 % lower frequency


def tube(do, di):
    """Round tube, outer and inner diameter in mm -> area m^2, I m^4, c m, J m^4."""
    do, di = do / 1000, di / 1000
    A = math.pi / 4 * (do ** 2 - di ** 2)
    I = math.pi / 64 * (do ** 4 - di ** 4)
    return dict(A=A, I=I, c=do / 2, J=2 * I, closed=True)


def box(b, h, t=None):
    """Rectangular box b wide, h deep, wall t (None = solid), mm."""
    b, h = b / 1000, h / 1000
    if t is None:
        A, I = b * h, b * h ** 3 / 12
        J = b * h ** 3 * (1 / 3 - 0.21 * h / b * (1 - h ** 4 / (12 * b ** 4))) if b >= h else None
    else:
        t = t / 1000
        bi, hi = b - 2 * t, h - 2 * t
        A, I = b * h - bi * hi, (b * h ** 3 - bi * hi ** 3) / 12
        J = 4 * ((b - t) * (h - t)) ** 2 * t / (2 * (b - t) + 2 * (h - t))   # Bredt, thin wall
    return dict(A=A, I=I, c=h / 2, J=J, closed=t is not None)


# name, material, section, shear modulus G (GPa) for twist
OPTIONS = [
    ("CF tube 16 x 14 mm", "CF/epoxy tube, roll-wrapped", tube(16, 14), 5.0),
    ("CF tube 12 x 10 mm", "CF/epoxy tube, roll-wrapped", tube(12, 10), 5.0),
    ("CF tube 18 x 16 mm", "CF/epoxy tube, roll-wrapped", tube(18, 16), 5.0),
    ("CF tube 20 x 18 mm", "CF/epoxy tube, roll-wrapped", tube(20, 18), 5.0),
    ("Al 6061 square 12 x 12 x 1", "Aluminium 6061-T6", box(12, 12, 1.0), 26.0),
    ("PA66-GF30 box 22 x 18 x 2", "PA66-GF30 (moulded)", box(22, 18, 2.0), 2.9),
    ("PETG printed box 20 x 20 x 1.2", "PETG (printed)", box(20, 20, 1.2), 0.75),
    ("PLA printed solid 20 x 20", "PLA (printed)", box(20, 20), 1.1),
]


def analyse(name, mat, s, G_gpa, T_tip=M.RD2_T_MAX):
    p = M.props(mat)
    E, rho = p["E"], p["rho"]
    EI = E * s["I"]
    m_tube = rho * s["A"] * TUBE_LEN
    k = 3 * EI / L ** 3                                  # tip stiffness, N/m
    defl_hover = M.RD2_T_HOVER / k
    defl_max = T_tip / k
    slope_max = T_tip * L ** 2 / (2 * EI)                # tip slope, rad (thrust tilts by this)
    Mroot = T_tip * L
    sigma = Mroot * s["c"] / s["I"]
    sf = p["strength"] / sigma
    m_eff = M.RD2_TIP_MASS + FITTINGS / 2 + 0.236 * rho * s["A"] * L
    f1 = math.sqrt(k / m_eff) / (2 * math.pi)
    # the motor's reaction torque at full thrust bends the arm sideways: a constant moment Q
    # along it turns the motor about the vertical by Q L / (E I)
    Q = M.RD2_C * T_tip
    twist = Q * L / EI
    # largest elastic energy the arm can store at the tip before it breaks
    F_break = p["strength"] * s["I"] / s["c"] / L
    U_break = F_break ** 2 / (2 * k)
    return dict(name=name, mat=mat, EI=EI, k=k, mass=m_tube, arm_mass=m_tube + FITTINGS,
                d_hover=defl_hover, d_max=defl_max, slope=slope_max, M=Mroot, sigma=sigma, sf=sf,
                f1=f1, twist=twist, F_break=F_break, U_break=U_break, rho=rho, E=E)


def drop_height(U, mass=M.RD2_MASS):
    return U / (mass * M.G)


def main():
    f1x = (M.RD2_F1_HOVER, M.RD2_F1_MAX)
    print(f"RD-2 arm: free length {L * 1000:.0f} mm, tip mass {M.RD2_TIP_MASS * 1000:.0f} g "
          f"+ fittings {FITTINGS * 1000 / 2:.0f} g, full thrust {M.RD2_T_MAX:.2f} N")
    print(f"excitation: 1x {f1x[0]:.1f}-{f1x[1]:.1f} Hz, blade pass {2 * f1x[0]:.0f}-{2 * f1x[1]:.0f} Hz;"
          f" target f1 >= 1.25 x {f1x[1]:.1f} = {1.25 * f1x[1]:.0f} Hz\n")
    hdr = (f"{'option':32s} {'EI':>6s} {'tube g':>6s} {'arm g':>6s} {'d hov':>6s} {'d max':>6s}"
           f" {'sigma':>6s} {'SF':>5s} {'f1 Hz':>6s} {'yaw':>6s}")
    print(hdr)
    print(f"{'':32s} {'N m2':>6s} {'':>6s} {'':>6s} {'mm':>6s} {'mm':>6s} {'MPa':>6s} {'':>5s} {'':>6s} {'deg':>6s}")
    rows = [analyse(*o) for o in OPTIONS]
    for r in rows:
        print(f"{r['name']:32s} {r['EI']:6.1f} {r['mass'] * 1000:6.1f} {r['arm_mass'] * 1000:6.1f}"
              f" {r['d_hover'] * 1000:6.2f} {r['d_max'] * 1000:6.2f} {r['sigma'] / 1e6:6.1f}"
              f" {r['sf']:5.0f} {r['f1']:6.0f} {math.degrees(r['twist']):6.3f}")
    # selection: mass budget; first mode above 1.25 x full-throttle 1x even after a 15 % loss
    # for a clamp that is not perfectly rigid; and the possible range of the mode (0.85 f1 to f1)
    # must not contain the blade-pass frequency in hover, where RD-2 spends most of its time
    f_min = 1.25 * M.RD2_F1_MAX / CLAMP
    bp = 2 * M.RD2_F1_HOVER
    print(f"\nChecks: arm <= {BUDGET * 1000:.1f} g (Ch 1 budget); f1 >= 1.25 x {M.RD2_F1_MAX:.1f} / {CLAMP}"
          f" = {f_min:.0f} Hz; range {CLAMP} f1 to f1 must not contain the hover blade pass {bp:.0f} Hz")
    for r in rows:
        ok_m, ok_f = r["arm_mass"] <= BUDGET, r["f1"] >= f_min
        ok_b = not (CLAMP * r["f1"] <= bp <= r["f1"])
        flag = "PASS" if ok_m and ok_f and ok_b else "fail"
        print(f"  {r['name']:32s} {r['f1'] * CLAMP:4.0f}-{r['f1']:3.0f} Hz  mass {'ok' if ok_m else 'NO':2s}"
              f"  f1 {'ok' if ok_f else 'NO':2s}  blade-pass {'ok' if ok_b else 'NO':2s}  {flag}")

    r = next(x for x in rows if x["name"].startswith("CF tube 20"))
    print(f"\nChosen: {r['name']}")
    print(f"  EI = {r['E'] / 1e9:.0f} GPa x {r['EI'] / r['E'] * 1e12:.0f} mm^4 = {r['EI']:.1f} N m^2;"
          f" k = 3EI/L^3 = {r['k']:.0f} N/m")
    print(f"  full thrust: tip {r['d_max'] * 1000:.3f} mm, tip slope {math.degrees(r['slope']):.3f} deg,"
          f" root moment {r['M']:.3f} N m, stress {r['sigma'] / 1e6:.1f} MPa (SF {r['sf']:.0f})")
    print(f"  first bending mode {r['f1']:.0f} Hz = {r['f1'] / M.RD2_F1_MAX:.2f} x full-throttle 1x;"
          f" with a 15 % softer clamp {r['f1'] * CLAMP:.0f} Hz")
    rpm_cross = r["f1"] / 2 * 60
    print(f"  blade pass meets f1 at {rpm_cross:.0f} rpm = {(rpm_cross / M.RD2_RPM_HOVER) ** 2:.2f} x hover thrust")
    print(f"  breaks at a tip force of {r['F_break']:.0f} N, storing {r['U_break']:.2f} J;"
          f" RD-2 dropped from {drop_height(r['U_break']) * 100:.0f} cm has that energy")
    U = M.RD2_MASS * M.G * 2.0
    print(f"  a 2 m fall brings {U:.1f} J = {U / r['U_break']:.0f} x what one arm can store")
    print(f"  tip slope at full thrust tilts the thrust by {math.degrees(r['slope']):.3f} deg"
          f" -> side force {M.RD2_T_MAX * math.sin(r['slope']) * 1000:.0f} mN")
    for x in rows[:3]:
        print(f"  for comparison {x['name']}: f1 {x['f1']:.0f} Hz, blade pass meets it at"
              f" {(x['f1'] * 30 / M.RD2_RPM_HOVER) ** 2:.2f} x hover thrust")

    # strain-gauge signal at hover (ECE link): quarter bridge, 5 V, gauge factor 2
    sec = tube(20, 18)
    sig_h = M.RD2_T_HOVER * L * sec["c"] / sec["I"]
    eps = sig_h / r["E"]
    v = 5.0 * 2.0 * eps / 4
    print(f"\nStrain gauge at the root, hover: sigma {sig_h / 1e6:.2f} MPa, strain {eps * 1e6:.0f} microstrain,"
          f" quarter-bridge output {v * 1e6:.0f} microvolts at 5 V")

    # what printed PLA would need to match the CF tube's EI
    EI_t = r["EI"]
    E_pla = M.props("PLA (printed)")["E"]
    a = (12 * EI_t / E_pla) ** 0.25
    m = a * a * TUBE_LEN * M.props("PLA (printed)")["rho"]
    print(f"Solid square PLA arm with the same EI: {a * 1000:.0f} x {a * 1000:.0f} mm, {m * 1000:.0f} g")


if __name__ == "__main__":
    main()
