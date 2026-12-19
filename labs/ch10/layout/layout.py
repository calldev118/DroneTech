"""RD-2 layout checks: the numbers behind the drawing (Section 10.2).

  1  propeller spacing: tip gap, minimum wheelbase, prop disc vs the centre plates
  2  arm free length from the real hub -> first bending mode (reuses labs/ch09/structures/arm.py)
  2b the same with the printed motor mount as a second spring (stiffness from fea/mount_fem.py)
  3  landing gear: static tip-over angle and the sideways landing speed that flips RD-2
  4  camera view vs propellers: how far the gimbal can tilt up before the props enter the picture
  5  magnetometer vs battery current: single wire, twisted pair, heading error
  6  IMU offset from the CG: what the accelerometer feels when RD-2 rotates

Positions are those of the CAD model (labs/ch10/cad/rd2_frame.py), CAD axes, mm.
Run:  python labs/ch10/layout/layout.py
"""
import json
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "ch09" / "structures"))
import rd2_geometry as G  # noqa: E402

MASS = json.loads((HERE.parent / "mass" / "rd2_mass.json").read_text())
PARTS = {p["name"]: p for p in MASS["parts"]}
M = MASS["total_mass_g"] / 1000
CG = np.array([sum(p["mass_g"] * p["com_mm"][k] for p in MASS["parts"]) for k in range(3)]) / (M * 1000)
GROUND_Z = PARTS["foot 1"]["com_mm"][2] - G.FOOT_D / 2          # bottom of the feet
PROP_Z = PARTS["propeller 1"]["com_mm"][2]
LENS = np.array([G.GIMBAL_X + 38.0, 0.0, -95.0])                  # front of the lens (CAD model)
COMPASS = np.array(PARTS["GNSS receiver"]["com_mm"])
sys.path.insert(0, str(HERE.parent / "mass"))
import mass_props  # noqa: E402
IYY = mass_props.to_frd(*mass_props.totals(MASS["parts"])[1:])[1][1, 1]   # kg m^2 about the CG
CDA = 0.05                                                        # m^2, RD-2 drag area C_D A (Ch 4)
g = 9.81


def spacing():
    print("1  Propeller spacing")
    d_adj = 2 * G.R_MOTOR * math.sin(math.radians(45))
    gap = d_adj - G.PROP_D
    print(f"   wheelbase {2 * G.R_MOTOR:.0f} mm, neighbouring motors {d_adj:.1f} mm apart,"
          f" {G.PROP_D:.0f} mm propellers -> tip gap {gap:.1f} mm ({gap / G.PROP_D * 100:.0f} % of D)")
    for frac in (0.10, 0.25):
        wb = G.PROP_D * (1 + frac) / math.sin(math.radians(45))
        print(f"   smallest wheelbase for a {frac * 100:.0f} % gap: {wb:.0f} mm")
    inner = G.R_MOTOR - G.PROP_D / 2
    corner_square = G.PLATE_HALF * math.sqrt(2)
    print(f"   prop disc inner edge at r = {inner:.0f} mm; a square 140 mm plate would reach"
          f" r = {corner_square:.0f} mm (inside the disc), so its corners are cut at r = {G.PLATE_CHAMFER_R:.0f}:"
          f" {inner - G.PLATE_CHAMFER_R:.0f} mm clear")
    esc_r = G.ESC_R
    print(f"   ESCs at r = {esc_r:.0f} mm (+-{G.ESC[0][0] / 2:.0f}): inside the disc from r = {inner:.0f},"
          " so the downwash cools them")


def arm_mode():
    import arm  # Chapter 9's arm model
    print("\n2  Arm free length and first bending mode")
    print(f"   Ch 9 assumed the clamp at r = 40 mm (free length 185 mm); the real hub clamps the tube"
          f" to r = {G.CLAMP_R1:.0f} mm -> free length {G.FREE_LEN:.0f} mm")
    mount_g = PARTS["motor mount 1"]["mass_g"]
    arm.L = G.FREE_LEN / 1000
    arm.TUBE_LEN = (G.TUBE_R1 - G.TUBE_R0) / 1000     # 159 mm cut length in the CAD model
    arm.FITTINGS = 2 * mount_g / 1000              # arm.py puts half of FITTINGS at the tip
    f_need = 1.25 * arm.M.RD2_F1_MAX / arm.CLAMP
    bp = 2 * arm.M.RD2_F1_HOVER
    for name, mat, s, Gm in arm.OPTIONS[:4]:
        r = arm.analyse(name, mat, s, Gm)
        ok = r["f1"] >= f_need and not (arm.CLAMP * r["f1"] <= bp <= r["f1"])
        print(f"   {name:20s} f1 = {r['f1']:4.0f} Hz (range {arm.CLAMP * r['f1']:.0f}-{r['f1']:.0f});"
              f" tube {r['mass'] * 1000:4.1f} g; {'meets R40' if ok else 'fails R40'}")
    print(f"   (R40: f1 >= {f_need:.0f} Hz and 0.85 f1..f1 clear of the {bp:.0f} Hz blade pass;"
          f" motor mount {mount_g:.1f} g from CAD)")


def tip_over():
    print("\n3  Landing gear and tipping over")
    foot = np.array(PARTS["foot 1"]["com_mm"][:2])
    d_edge = abs(foot[0])                         # feet at (+-106, +-106): edge line x = +-106
    h = CG[2] - GROUND_Z
    ang = math.degrees(math.atan2(d_edge, h))
    print(f"   feet at ({foot[0]:.0f}, {foot[1]:.0f}) mm; ground at z = {GROUND_Z:.0f}; CG {h:.0f} mm above it")
    print(f"   distance from the CG to the line joining two feet: {d_edge:.0f} mm"
          f" -> static tip-over angle {ang:.1f} deg")
    r = math.hypot(d_edge, h) / 1000
    dH = r - h / 1000
    Ip = IYY + M * r ** 2                          # about the foot line (parallel axis)
    v = math.sqrt(2 * g * dH * Ip / M) / (h / 1000)
    print(f"   to tip over, the CG must rise {dH * 1000:.0f} mm; landing with sideways speed v, the"
          f" feet stop and RD-2 pivots: m v h = I_p w")
    print(f"   I_p = Iyy + m r^2 = {Ip:.4f} kg m^2 -> it flips if v > {v:.2f} m/s")
    for leg in (150, 180, 220):
        hh = h - G.LEG_L + leg
        print(f"     legs {leg} mm: angle {math.degrees(math.atan2(d_edge, hh)):.0f} deg,"
              f" camera clearance {PARTS['camera + gimbal']['com_mm'][2] - 40 - (GROUND_Z - leg + G.LEG_L):.0f} mm")


def camera_view(hfov=73.7, vfov=45.7):
    """Smallest gimbal pitch-up (deg, relative to the body) at which a propeller tip enters the frame."""
    print("\n4  Camera view vs propellers")
    tips = []
    for i in (1, 3):                              # the two front propellers
        cx, cy = G.motor_xy(i)
        for a in np.linspace(0, 2 * math.pi, 721):
            tips.append((cx + G.PROP_D / 2 * math.cos(a), cy + G.PROP_D / 2 * math.sin(a), PROP_Z))
    tips = np.array(tips) - LENS
    th, tv = math.tan(math.radians(hfov / 2)), math.tan(math.radians(vfov / 2))
    first = None
    for up in np.arange(0, 90.01, 0.25):
        c, s = math.cos(math.radians(up)), math.sin(math.radians(up))
        xc = tips[:, 0] * c + tips[:, 2] * s       # camera x along the optical axis
        zc = -tips[:, 0] * s + tips[:, 2] * c
        seen = (xc > 0) & (np.abs(tips[:, 1] / xc) < th) & (np.abs(zc / xc) < tv)
        if seen.any():
            first = up
            break
    print(f"   lens at x = {LENS[0]:.0f}, z = {LENS[2]:.0f} mm; prop discs at z = {PROP_Z:.0f};"
          f" 24 mm-equivalent lens, 16:9: {hfov:.1f} x {vfov:.1f} deg")
    print(f"   level camera: no propeller in view. Tilting up, the tips enter the top corners at"
          f" {first:.1f} deg up")
    q = 0.5 * 1.225 * CDA                         # drag D = q v^2; steady flight: tan(pitch) = D / W
    for v_ms in (5, 10, 15):
        pitch = math.degrees(math.atan(q * v_ms ** 2 / (M * g)))
        print(f"     flying at {v_ms:2d} m/s RD-2 pitches about {pitch:4.1f} deg nose down; a level shot"
              f" needs the gimbal {pitch:4.1f} deg up -> {'props in view' if pitch > first else 'clear'}")
    v_props = math.sqrt(math.tan(math.radians(first)) * M * g / q)
    print(f"   faster than {v_props:.1f} m/s, the propeller tips appear at the top of a level shot")
    return first


def compass():
    print("\n5  Magnetometer vs battery current")
    pm = np.array(PARTS["power module"]["com_mm"])
    r = np.linalg.norm(COMPASS - pm) / 1000
    mu0_2pi = 2e-7
    H = 40.0                                      # uT, horizontal part of the Earth's field, south India
    for I in (12.4, 34.0):                        # hover and full-throttle battery current, A
        b1 = mu0_2pi * I / r * 1e6
        b2 = mu0_2pi * I * 0.006 / r ** 2 * 1e6    # supply and return 6 mm apart (twisted)
        print(f"   {I:4.1f} A at {r * 1000:.0f} mm: one wire {b1:5.1f} uT (heading error up to"
              f" {math.degrees(math.atan(b1 / H)):2.0f} deg); twisted pair {b2:4.2f} uT"
              f" ({math.degrees(math.atan(b2 / H)):.1f} deg)")
    print(f"   Earth's horizontal field here ~{H:.0f} uT: keep power leads twisted and the compass"
          f" {COMPASS[2]:.0f} mm up the mast")


def imu_offset():
    print("\n6  IMU offset from the centre of gravity")
    fc = np.array(PARTS["FC board"]["com_mm"])
    d = (fc - CG) / 1000
    print(f"   CG at z = {CG[2]:.1f} mm, FC board at z = {fc[2]:.1f}: the IMU sits {d[2] * 1000:.0f} mm above the CG")
    for rate in (200, 400):
        w = math.radians(rate)
        print(f"     rolling at {rate} deg/s the accelerometer feels w^2 r = {w * w * abs(d[2]):.2f} m/s^2"
              f" that the CG does not (tell the autopilot: INS_POS1_Z = {-d[2]:.3f} m, FRD)")


def arm_with_mount():
    """R40 again, with the printed motor mount as a second spring in series with the tube.
    The mount's stiffness is thrust / largest displacement from the FEA (fea/mount_fem.py): the
    largest displacement is at the plate's edge, more than at the motor's axis, so this errs low."""
    import arm
    fea = json.loads((HERE.parent / "fea" / "results" / "mount_fem.json").read_text())
    print("\n2b Arm + motor mount as two springs in series (FEA mount stiffness)")
    bp = 2 * arm.M.RD2_F1_HOVER
    f_need = 1.25 * arm.M.RD2_F1_MAX / arm.CLAMP
    for name, mat, s_, Gm in (arm.OPTIONS[0], arm.OPTIONS[3]):
        r = arm.analyse(name, mat, s_, Gm)
        for rev in ("A", "B"):
            k_m = 1 / (fea[rev]["disp"] * 1e-3)            # N/m (disp is mm per N)
            k_c = 1 / (1 / r["k"] + 1 / k_m)
            f = r["f1"] * math.sqrt(k_c / r["k"])
            ok = f >= f_need and not (arm.CLAMP * f <= bp <= f)
            print(f"   {name:20s} + mount rev {rev}: k arm {r['k'] / 1000:5.0f}, mount {k_m / 1000:5.0f},"
                  f" together {k_c / 1000:5.0f} kN/m -> f1 {f:4.0f} Hz (range {arm.CLAMP * f:.0f}-{f:.0f})"
                  f" {'meets R40' if ok else 'fails R40'}")


if __name__ == "__main__":
    spacing()
    arm_mode()
    arm_with_mount()
    tip_over()
    camera_view()
    compass()
    imu_offset()
