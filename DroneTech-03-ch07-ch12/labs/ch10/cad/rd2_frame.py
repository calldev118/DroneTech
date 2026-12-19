"""RD-2's airframe in FreeCAD, built from rd2_geometry.py (book Chapter 10, Sections 10.3-10.6).

Run without a window (FreeCAD 1.x or later; book: 26.3):
    freecadcmd labs/ch10/cad/rd2_frame.py              (Linux/WSL: tools/freecad/fc.sh freecadcmd ...)
or in the FreeCAD window: Macro > Macros... > select this file > Execute.

Writes to labs/ch10/cad/results/:
    rd2_frame.FCStd      the assembly, one object per part, grouped (open it in FreeCAD)
    rd2_frame.step       the same for any other CAD program
    stl/*.stl            the printed parts, ready for a slicer
    dxf/*.dxf            the carbon plates' outlines and holes, for the CNC router
    rd2_mass.json        every part's mass, centre of mass and inertia (read by mass/mass_props.py)
Every part is a solid; made parts get their mass from volume x density, bought parts
(motors, battery, camera...) are simple shapes given their real mass.
"""
import json
import math
import os
import sys

sys.dont_write_bytecode = True       # FreeCAD's Python ignores PYTHONDONTWRITEBYTECODE

import FreeCAD as App
import Part
from FreeCAD import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "layout"))
import rd2_geometry as G  # noqa: E402

OUT = os.path.join(HERE, "results")
V = Vector
Z = V(0, 0, 1)

# colours (r, g, b) used by render.py: carbon, printed, aluminium, bought parts
COL = {"CF": (0.16, 0.16, 0.18), "PA-CF": (0.85, 0.45, 0.10), "PETG": (0.95, 0.95, 0.93),
       "TPU": (0.16, 0.54, 0.29), "AL": (0.30, 0.55, 0.85), "motor": (0.55, 0.57, 0.60),
       "prop": (0.10, 0.10, 0.10), "battery": (0.95, 0.75, 0.15), "esc": (0.11, 0.31, 0.54),
       "fc": (0.11, 0.31, 0.54), "board": (0.10, 0.45, 0.25), "gnss": (0.25, 0.25, 0.28),
       "gimbal": (0.35, 0.35, 0.38), "grommet": (0.85, 0.20, 0.15)}


# ---------------------------------------------------------------- shape helpers
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl_z(x, y, d, z0, z1):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), Z)


def tube_x(d_out, d_in, x0, x1, y=0.0, z=0.0):
    """Tube along x (in arm or rail coordinates)."""
    o = Part.makeCylinder(d_out / 2, x1 - x0, V(x0, y, z), V(1, 0, 0))
    if d_in <= 0:
        return o
    return o.cut(Part.makeCylinder(d_in / 2, x1 - x0 + 2, V(x0 - 1, y, z), V(1, 0, 0)))


def on_arm(shape, i):
    """Build along +x (radial), then turn onto arm i."""
    s = shape.copy()
    s.rotate(V(0, 0, 0), Z, G.ARM_ANGLES[i])
    return s


def prism(points, z0, z1):
    w = Part.makePolygon([V(x, y, z0) for x, y in points] + [V(points[0][0], points[0][1], z0)])
    return Part.Face(w).extrude(V(0, 0, z1 - z0))


def clean(s):
    try:
        return s.removeSplitter()
    except Exception:
        return s


# ---------------------------------------------------------------- bolt and hole positions
def clamp_bolts_xy():
    pts = []
    for i in (1, 2, 3, 4):
        c, s = G.arm_dir(i)
        for r, side in G.CLAMP_BOLTS:
            pts.append((r * c - side * s, r * s + side * c))
    return pts


def plate(z0, z1, holes, extra_holes=()):
    p = prism(G.plate_outline(), z0, z1)
    for x, y, d in list(holes) + [(x, y, 3.2) for x, y in G.STANDOFFS] + \
            [(x, y, 3.2) for x, y in clamp_bolts_xy()] + list(extra_holes):
        p = p.cut(cyl_z(x, y, d, z0 - 1, z1 + 1))
    return p


# ---------------------------------------------------------------- the parts
def build():
    P = []    # (name, group, shape, material or None, mass g or None, colour, kind, process)
    h = G.PLATE_GAP / 2
    rail_bolts = [(x, sy * G.RAIL_Y) for x in G.RAIL_CLAMPS_X for sy in (1, -1)]
    gnss_holes = [(G.GNSS_X + dx, dy, 3.2) for dx in (-7, 7) for dy in (-7, 7)]
    P.append(("top plate", "Frame", plate(h, h + G.T_TOP, G.TOP_HOLES, gnss_holes),
              "CF plate", None, COL["CF"], "made", "CNC-routed 1.5 mm carbon"))
    P.append(("bottom plate", "Frame",
              plate(-h - G.T_BOTTOM, -h, G.BOTTOM_HOLES, [(x, y, 3.2) for x, y in rail_bolts]),
              "CF plate", None, COL["CF"], "made", "CNC-routed 2.0 mm carbon"))
    for k, (x, y) in enumerate(G.STANDOFFS, 1):
        P.append((f"standoff {k}", "Frame", cyl_z(x, y, 5.0, -h, h).cut(cyl_z(x, y, 2.5, -h - 1, h + 1)),
                  "aluminium", None, COL["AL"], "bought", "M3 x 30 aluminium standoff"))

    for i in (1, 2, 3, 4):
        # arm clamp: a block between the plates, split in two halves on the arm's centre line
        blk = box(G.CLAMP_R0, G.CLAMP_R1, -G.CLAMP_W / 2, G.CLAMP_W / 2, -h, h)
        blk = blk.cut(tube_x(G.TUBE_OD, 0, G.CLAMP_R0 - 1, G.CLAMP_R1 + 1))
        for r, side in G.CLAMP_BOLTS:
            blk = blk.cut(cyl_z(r, side, 3.2, -h - 1, h + 1))
        if G.CLAMP_POCKETS:                          # side pockets between the bolts, 2 mm wall to the tube
            for sy in (1, -1):
                blk = blk.cut(box(57.0, 68.0, min(sy * 12.0, sy * 19.0), max(sy * 12.0, sy * 19.0),
                                  -h + 2.5, h - 2.5))
        top = blk.common(box(0, 200, -50, 50, 0, h + 1))
        bot = blk.common(box(0, 200, -50, 50, -h - 1, 0))
        P.append((f"arm clamp {i} upper", "Frame", on_arm(clean(top), i), "PA-CF printed", None,
                  COL["PA-CF"], "made", "printed PA-CF, 4 walls"))
        P.append((f"arm clamp {i} lower", "Frame", on_arm(clean(bot), i), "PA-CF printed", None,
                  COL["PA-CF"], "made", "printed PA-CF, 4 walls"))
        # arm tube
        P.append((f"arm tube {i}", "Frame", on_arm(tube_x(G.TUBE_OD, G.TUBE_ID, G.TUBE_R0, G.TUBE_R1), i),
                  "CF tube", None, COL["CF"], "made", "20 x 18 mm roll-wrapped carbon, cut to length"))
        # motor mount: a socket over the tube's end and a plate for the motor beyond it
        r = G.R_MOTOR
        sock0, sock1 = G.TUBE_R1 + 2.0 - G.MOUNT_SOCKET, G.TUBE_R1 + 2.0
        ro = G.TUBE_OD / 2 + G.MOUNT_WALL
        zt = ro                                      # top of the socket
        mp = G.MOUNT_PLATE / 2
        mount = tube_x(2 * ro, 0, sock0, sock1)
        mount = mount.fuse(box(sock0, r + mp, -mp, mp, zt, zt + G.MOUNT_PLATE_T))
        mount = mount.fuse(box(sock0, sock1, -ro, ro, 0, zt))
        for side in (-mp, mp - G.MOUNT_RIB):         # two ribs under the plate's edges
            mount = mount.fuse(box(sock1 - 1, r + mp, side, side + G.MOUNT_RIB, zt - 8, zt))
        mount = mount.cut(tube_x(G.TUBE_OD, 0, sock0 - 1, G.TUBE_R1 + 0.01))
        for dx, dy in ((8, 0), (-8, 0), (0, 9.5), (0, -9.5)):          # 16 x 19 mm pattern
            mount = mount.cut(cyl_z(r + dx, dy, 3.2, zt - 1, zt + G.MOUNT_PLATE_T + 1))
        mount = mount.cut(cyl_z(r, 0, 8.0, zt - 1, zt + G.MOUNT_PLATE_T + 1))
        if G.V2:                                     # lightening holes in the plate's corners
            for dx in (-11.5, 11.5):
                for dy in (-11.5, 11.5):
                    mount = mount.cut(cyl_z(r + dx, dy, 6.0, zt - 1, zt + G.MOUNT_PLATE_T + 1))
        P.append((f"motor mount {i}", "Frame", on_arm(clean(mount), i), "PA-CF printed", None,
                  COL["PA-CF"], "made", "printed PA-CF, 4 walls"))
        # motor and propeller (bought): simple shapes with their real masses
        zm = zt + G.MOUNT_PLATE_T
        mot = cyl_z(r, 0, G.MOTOR_D, zm, zm + G.MOTOR_H).fuse(cyl_z(r, 0, 5.0, zm + G.MOTOR_H, zm + G.MOTOR_H + 6))
        P.append((f"motor {i}", "Propulsion", on_arm(mot, i), None, G.MOTOR_MASS, COL["motor"], "bought",
                  f"22xx 900 KV motor, {G.SPIN[i]}"))
        zp = zm + G.MOTOR_H + 1
        hub = cyl_z(0, 0, G.PROP_HUB_D, zp, zp + G.PROP_HUB_H)
        R = G.PROP_D / 2
        blade = [(4, -11), (R * 0.35, -12), (R * 0.85, -8), (R, -4), (R, 3), (R * 0.85, 6),
                 (R * 0.35, 9), (4, 9)]
        bl = prism(blade, zp + 3, zp + 5.5)
        bl2 = bl.copy()
        bl2.rotate(V(0, 0, 0), Z, 180)
        prop = hub.fuse(bl).fuse(bl2)
        prop.translate(V(r, 0, 0))
        prop.rotate(V(r, 0, 0), Z, 30 + 25 * i)                         # blades at different angles
        P.append((f"propeller {i}", "Propulsion", on_arm(prop, i), None, G.PROP_MASS, COL["prop"], "bought",
                  "10 x 4.7 in, two blades"))
        # ESC under the arm, in the downwash
        (el, ew, et), em = G.ESC
        esc = box(G.ESC_R - el / 2, G.ESC_R + el / 2, -ew / 2, ew / 2, -G.TUBE_OD / 2 - et, -G.TUBE_OD / 2)
        P.append((f"ESC {i}", "Propulsion", on_arm(esc, i), None, em, COL["esc"], "bought", "30 A ESC"))
        # landing leg: a clamp on the arm, a carbon tube and a TPU foot
        lr, cw = G.LEG_R, G.LEG_CLAMP_W
        sleeve = tube_x(G.TUBE_OD + 2 * G.LEG_CLAMP_WALL, 0, lr - cw / 2, lr + cw / 2)
        socket = cyl_z(lr, 0, G.LEG_OD + 2 * G.LEG_CLAMP_WALL, -G.TUBE_OD / 2 - 28, -G.TUBE_OD / 2 + 2)
        lc = sleeve.fuse(socket).cut(tube_x(G.TUBE_OD, 0, lr - cw, lr + cw))
        lc = lc.cut(cyl_z(lr, 0, G.LEG_OD, -G.TUBE_OD / 2 - 30, -G.TUBE_OD / 2 - 2))
        P.append((f"leg clamp {i}", "Frame", on_arm(clean(lc), i), "PA-CF printed", None, COL["PA-CF"], "made",
                  "printed PA-CF, 4 walls"))
        z_top = -G.TUBE_OD / 2 - 2
        z_foot = z_top - G.LEG_L
        P.append((f"leg {i}", "Frame", on_arm(cyl_z(lr, 0, G.LEG_OD, z_foot, z_top).cut(
            cyl_z(lr, 0, G.LEG_ID, z_foot - 1, z_top + 1)), i), "CF tube", None, COL["CF"], "made",
            "10 x 8 mm carbon tube"))
        foot = Part.makeSphere(G.FOOT_D / 2, V(lr, 0, z_foot)).cut(cyl_z(lr, 0, G.LEG_OD, z_foot, z_foot + 10))
        P.append((f"foot {i}", "Frame", on_arm(foot, i), "TPU printed", None, COL["TPU"], "made", "printed TPU 95A"))

    # payload rails, their clamps, the battery tray and the gimbal plate
    rz = G.RAIL_Z
    for sy, side in ((1, "left"), (-1, "right")):
        y = sy * G.RAIL_Y
        P.append((f"rail {side}", "Frame", tube_x(G.LEG_OD, G.LEG_ID, G.RAIL_X0, G.RAIL_X1, y, rz), "CF tube",
                  None, COL["CF"], "made", "10 x 8 mm carbon tube"))
        for x in G.RAIL_CLAMPS_X:
            rc = box(x - 8, x + 8, y - 9, y + 9, rz - 7, -h - G.T_BOTTOM)
            rc = rc.cut(tube_x(G.LEG_OD, 0, x - 9, x + 9, y, rz)).cut(cyl_z(x, y, 3.2, rz, 0))
            P.append((f"rail clamp {side} {'front' if x > 0 else 'rear'}", "Frame", clean(rc), "PA-CF printed",
                      None, COL["PA-CF"], "made", "printed PA-CF"))
    (bl_, bw, bh), bm = G.BATTERY
    tray_top = rz - G.LEG_OD / 2

    def hanger(x0, x1, w, t, name, mat, col, windows=False):
        """A plate under the rails with four hooks round them."""
        s = box(x0, x1, -w / 2, w / 2, tray_top - t, tray_top)
        for xx in (x0 + 6, x1 - 6):
            for sy in (1, -1):
                hk = box(xx - 6, xx + 6, sy * G.RAIL_Y - 8, sy * G.RAIL_Y + 8, tray_top - t, rz + 3)
                s = s.fuse(hk)
        for sy in (1, -1):
            s = s.cut(tube_x(G.LEG_OD + 0.4, 0, x0 - 1, x1 + 1, sy * G.RAIL_Y, rz))
        if windows:
            n = 3 if x1 - x0 > 100 else 1
            pitch = (x1 - x0 - 24) / n
            for k in range(n):
                xa = x0 + 12 + k * pitch + 4
                s = s.cut(box(xa, xa + pitch - 8, -w / 2 + 9, w / 2 - 9, tray_top - t - 1, tray_top + 1))
        return (name, "Frame", clean(s), mat, None, col, "made", "printed")

    P.append(hanger(-G.TRAY_LEN / 2, G.TRAY_LEN / 2, G.TRAY_W, G.TRAY_T, "battery tray", "PETG printed", COL["PETG"],
                    G.TRAY_WINDOWS))
    gx = G.GIMBAL_X
    P.append(hanger(gx - 28, gx + 28, 72, 3.0, "gimbal plate", "PETG printed", COL["PETG"], G.V2))
    (gl, gw, gh), gm = G.GIMBAL_CAM
    gz1 = tray_top - 3.0 - 10.0                     # top of the gimbal's own mounting plate
    cam = box(gx - 30, gx + 30, -30, 30, gz1 - 3, gz1)                 # gimbal top plate
    for dx in (-20, 20):                                                # rubber damping balls
        for dy in (-22, 22):
            cam = cam.fuse(Part.makeSphere(5.0, V(gx + dx, dy, gz1 + 5)))
    cam = cam.fuse(cyl_z(gx, 0, 30, gz1 - 18, gz1 - 3))                # yaw/roll motor
    cam = cam.fuse(box(gx - 8, gx + 8, -36, 36, gz1 - 24, gz1 - 18))   # yoke
    for sy in (1, -1):
        cam = cam.fuse(box(gx - 8, gx + 8, sy * 30 - 3, sy * 30 + 3, gz1 - 70, gz1 - 18))
        cam = cam.fuse(Part.makeCylinder(11, 8, V(gx, sy * 36 - (8 if sy > 0 else 0), gz1 - 52), V(0, 1, 0)))  # pitch motor
    cam = cam.fuse(box(gx - 26, gx + 22, -26, 26, gz1 - 72, gz1 - 32))  # camera body
    cam = cam.fuse(Part.makeCylinder(13, 16, V(gx + 22, 0, gz1 - 52), V(1, 0, 0)))   # lens
    P.append(("camera + gimbal", "Payload", clean(cam), None, gm, COL["gimbal"], "bought", "2-axis gimbal with camera"))
    battery = box(-bl_ / 2, bl_ / 2, -bw / 2, bw / 2, tray_top - G.TRAY_T - bh, tray_top - G.TRAY_T)
    P.append(("battery", "Power", battery, None, bm, COL["battery"], "bought", "4S 5000 mAh LiPo"))

    # avionics between the plates (the Ch 9 stack-up) and on top
    (fl, fw), fm = G.FC_CASE
    z = -h
    case = box(-fl / 2, fl / 2, -fw / 2, fw / 2, z, z + 2.0)
    P.append(("FC case base", "Avionics", case, None, 6.0, COL["fc"], "bought", "flight controller case"))
    for dx in (-22, 22):
        for dy in (-15, 15):
            P.append((f"grommet {dx:+d} {dy:+d}", "Avionics", cyl_z(dx, dy, 8.0, z + 2, z + 8), None, 1.0,
                      COL["grommet"], "bought", "silicone grommet"))
    P.append(("FC board", "Avionics", box(-26, 26, -19, 19, z + 8, z + 9.6), None, 12.0, COL["board"], "bought",
              "flight controller board"))
    P.append(("FC electronics", "Avionics", box(-22, 22, -15, 15, z + 9.6, z + 29.2), None, fm - 6 - 4 - 12,
              COL["fc"], "bought", "flight controller cover and parts"))
    (pl, pw, ph), pm = G.POWER_MODULE
    P.append(("power module", "Power", box(-55 - pl / 2, -55 + pl / 2, -pw / 2, pw / 2, z, z + ph), None, pm,
              COL["esc"], "bought", "power module"))
    (rl, rw, rh), rm = G.RX_TELEM
    zt = h + G.T_TOP
    P.append(("receiver + telemetry", "Avionics", box(40 - rl / 2, 40 + rl / 2, -rw / 2, rw / 2, zt, zt + rh), None,
              rm, COL["fc"], "bought", "RC receiver and telemetry radio"))
    gxm = G.GNSS_X
    base = box(gxm - 11, gxm + 11, -11, 11, zt, zt + 8).cut(cyl_z(gxm, 0, 8.2, zt + 2, zt + 9))
    P.append(("GNSS mast base", "Frame", clean(base), "PA-CF printed", None, COL["PA-CF"], "made", "printed PA-CF"))
    P.append(("GNSS mast", "Frame", cyl_z(gxm, 0, 8.0, zt + 2, zt + 2 + G.GNSS_MAST_H).cut(
        cyl_z(gxm, 0, 6.0, zt + 1, zt + 3 + G.GNSS_MAST_H)), "CF tube", None, COL["CF"], "made", "8 x 6 mm carbon tube"))
    (gd, gh2), gm2 = G.GNSS
    zg = zt + 2 + G.GNSS_MAST_H
    P.append(("GNSS receiver", "Avionics", cyl_z(gxm, 0, gd, zg, zg + gh2), None, gm2, COL["gnss"], "bought",
              "GNSS receiver and compass"))
    return P


# ---------------------------------------------------------------- mass properties
def mass_props(name, shape, material, mass):
    """Mass (g), centre of mass (mm) and inertia about it (kg m^2) of a part made of one or more solids."""
    solids = shape.Solids
    vol = sum(s.Volume for s in solids)                 # mm^3
    rho = G.DENSITY[material] / 1000.0 if material else mass / vol    # g/mm^3
    m = rho * vol
    c = [sum(s.Volume * getattr(s.CenterOfMass, a) for s in solids) / vol for a in "xyz"]
    I = [[0.0] * 3 for _ in range(3)]
    for s in solids:                                    # each solid about the part's centre (parallel axis)
        M = s.MatrixOfInertia                           # about the solid's own centre, unit density, mm^5
        Ms = [[M.A11, M.A12, M.A13], [M.A21, M.A22, M.A23], [M.A31, M.A32, M.A33]]
        d = [getattr(s.CenterOfMass, a) - c[k] for k, a in enumerate("xyz")]
        dd = sum(v * v for v in d)
        for a in range(3):
            for b in range(3):
                I[a][b] += Ms[a][b] + s.Volume * ((dd if a == b else 0.0) - d[a] * d[b])
    I = [[rho * v * 1e-9 for v in row] for row in I]    # g mm^2 -> kg m^2 (x 1e-3 x 1e-6)
    return m, tuple(c), I


def write_stl(name, shape, done):
    """One binary STL per kind of printed part (0.02 mm chordal error, finer than any printer),
    with the number to print in its name: arm_clamp_upper_x4.stl."""
    import Mesh  # noqa: F401  (registers the mesh writer)
    import MeshPart
    words = [w for w in name.split() if not w.isdigit() and w not in ("left", "right", "front", "rear")]
    kind = "_".join(words)
    if kind in done:
        return
    count = {"arm_clamp_upper": 4, "arm_clamp_lower": 4, "motor_mount": 4, "leg_clamp": 4, "foot": 4,
             "rail_clamp": 4}.get(kind, 1)
    done.add(kind)
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.02, AngularDeflection=0.25, Relative=False)
    mesh.write(os.path.join(OUT, "stl", f"{kind}_x{count}.stl"))


def write_dxf(path, outline, circles):
    """A minimal DXF (R12, ASCII): LINEs for the outline, CIRCLEs for the holes, in mm."""
    L = ["0", "SECTION", "2", "ENTITIES"]
    n = len(outline)
    for k in range(n):
        (x1, y1), (x2, y2) = outline[k], outline[(k + 1) % n]
        L += ["0", "LINE", "8", "CUT", "10", f"{x1:.3f}", "20", f"{y1:.3f}", "11", f"{x2:.3f}", "21", f"{y2:.3f}"]
    for x, y, d in circles:
        L += ["0", "CIRCLE", "8", "CUT", "10", f"{x:.3f}", "20", f"{y:.3f}", "40", f"{d / 2:.3f}"]
    L += ["0", "ENDSEC", "0", "EOF"]
    with open(path, "w") as f:
        f.write("\n".join(L) + "\n")


def main():
    os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "dxf"), exist_ok=True)
    doc = App.newDocument("RD2_frame")
    groups = {}
    rows = []
    stl_done = set()
    for name, group, shape, material, mass, col, kind, process in build():
        if group not in groups:
            groups[group] = doc.addObject("App::DocumentObjectGroup", group)
        obj = doc.addObject("Part::Feature", name.replace(" ", "_").replace("+", "and"))
        obj.Label = name
        obj.Shape = shape
        for prop, val in (("Material", material or "bought"), ("Kind", kind), ("Process", process),
                          ("BookColor", ",".join(f"{c:.3f}" for c in col))):
            obj.addProperty("App::PropertyString", prop, "RD2")
            setattr(obj, prop, val)
        groups[group].addObject(obj)
        m, c, I = mass_props(name, shape, material, mass)
        obj.addProperty("App::PropertyFloat", "MassG", "RD2")
        obj.MassG = m
        rows.append(dict(name=name, object=obj.Name, group=group, material=material or "bought", kind=kind,
                         process=process, mass_g=round(m, 2), com_mm=[round(v, 2) for v in c],
                         inertia_kgm2=[[float(f"{v:.6e}") for v in row] for row in I],
                         volume_mm3=round(shape.Volume, 1)))
        if G.V2 and material and "printed" in material:
            write_stl(name, shape, stl_done)
    doc.recompute()
    rows.append(dict(name="wiring, connectors, screws", object=None, group="Power", material="bought",
                     kind="bought", process="no geometry: a ring of 80 mm radius at the arms' level",
                     mass_g=G.WIRING_MASS, com_mm=[0.0, 0.0, 0.0],
                     inertia_kgm2=[[G.WIRING_MASS * 1e-3 * 0.08 ** 2 * f if a == b else 0.0 for b in range(3)]
                                   for a, f in zip(range(3), (0.5, 0.5, 1.0))], volume_mm3=0.0))

    # put the battery where the CG falls on the thrust centre (x = 0), as Section 10.2 does by hand;
    # the tray slides on the rails with the battery, so both move: (m_bat + m_tray) x_b = -sum(m x)
    moving = ("battery", "battery tray")
    m_move = sum(r["mass_g"] for r in rows if r["name"] in moving)
    mx = sum(r["mass_g"] * r["com_mm"][0] for r in rows if r["name"] not in moving)
    xb = -mx / m_move
    for r in rows:
        if r["name"] in moving:
            r["com_mm"][0] += xb
            o = doc.getObject(r["object"])
            o.Placement.Base = V(xb, 0, 0)
    doc.recompute()

    m_tot = sum(r["mass_g"] for r in rows)
    tag = "" if G.V2 else "_v1"
    data = dict(note="RD-2 parts from labs/ch10/cad/rd2_frame.py; CAD axes x forward, y left, z up, mm; "
                            "inertia about each part's own centre of mass, kg m^2, CAD axes",
                       battery_x_mm=round(xb, 2), total_mass_g=round(m_tot, 1), parts=rows)
    for folder in (OUT, os.path.join(HERE, "..", "mass")):    # mass/ keeps a copy for the plain-Python labs
        with open(os.path.join(folder, f"rd2_mass{tag}.json"), "w") as f:
            json.dump(data, f, indent=1)

    frame = sum(r["mass_g"] for r in rows if r["group"] == "Frame")
    if not G.V2:                                 # the first pass: mass table only, keep version 2's files
        print(f"version 1: all-up {m_tot:.0f} g; frame {frame:.0f} g")
        return
    for nm, t0, t1, holes, extra in (("top_plate", G.PLATE_GAP / 2, 0, G.TOP_HOLES,
                                      [(G.GNSS_X + dx, dy, 3.2) for dx in (-7, 7) for dy in (-7, 7)]),
                                     ("bottom_plate", 0, 0, G.BOTTOM_HOLES,
                                      [(x, sy * G.RAIL_Y, 3.2) for x in G.RAIL_CLAMPS_X for sy in (1, -1)])):
        circ = list(holes) + [(x, y, 3.2) for x, y in G.STANDOFFS] + [(x, y, 3.2) for x, y in clamp_bolts_xy()] + extra
        write_dxf(os.path.join(OUT, "dxf", nm + ".dxf"), G.plate_outline(), circ)

    objs = [o for o in doc.Objects if o.TypeId == "Part::Feature"]
    Part.export(objs, os.path.join(OUT, "rd2_frame.step"))
    fc = os.path.join(OUT, "rd2_frame.FCStd")
    if os.path.exists(fc):
        os.remove(fc)                            # so FreeCAD does not keep a .FCBak copy
    doc.saveAs(fc)
    print(f"{len(rows)} parts, all-up mass {m_tot:.0f} g; frame {frame:.0f} g (budget {G.BUDGET_FRAME:.0f} g); "
          f"battery centre at x = {xb:+.1f} mm")
    print("written:", OUT)


# freecadcmd runs this file under its own module name, so other scripts that only want build()
# set RD2_NO_MAIN=1 before importing it.
if os.environ.get("RD2_NO_MAIN") != "1":
    main()
