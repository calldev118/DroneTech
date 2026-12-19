"""RD-2's motor mount as a parametric Part Design body driven by a spreadsheet (Chapter 10, Lab 10.1).

This is the way you will model parts by hand in FreeCAD; the script does the same clicks:
  1 a Spreadsheet 'Params' with named cells (aliases): tube_d, wall, plate, ...
  2 a Body; sketches attached to its origin planes, each FULLY constrained, with the
    dimensions written as expressions of the spreadsheet (e.g. =Params.plate / 2)
  3 features: Pad (plate), Pad (socket), Pocket (bore), Pad + Mirrored (ribs),
    Pocket (motor and lightening holes), Fillet (plate corners)
Change a cell in Params, press Recompute, and the whole part follows.

    freecadcmd labs/ch10/cad/motor_mount.py      ->  results/motor_mount.FCStd, results/stl/...
Coordinates: origin on the motor's axis at the height of the arm's centre line, x out along the arm.
"""
import os

import FreeCAD as App
import Part
import Sketcher
from FreeCAD import Placement, Rotation, Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")

PARAMS = [  # alias, value, unit, meaning
    ("tube_d", 20.0, "mm", "arm tube outside diameter"),
    ("wall", 3.0, "mm", "socket wall round the tube"),
    ("socket_len", 16.0, "mm", "socket length over the tube's end"),
    ("socket_gap", 14.0, "mm", "motor axis to the socket's outer end"),
    ("plate", 34.0, "mm", "motor plate, square"),
    ("plate_t", 3.0, "mm", "motor plate thickness"),
    ("hole_a", 16.0, "mm", "motor hole spacing along the arm"),
    ("hole_b", 19.0, "mm", "motor hole spacing across the arm"),
    ("hole_d", 3.2, "mm", "M3 clearance hole"),
    ("centre_d", 8.0, "mm", "hole for the motor's shaft circlip"),
    ("light_d", 6.0, "mm", "lightening holes"),
    ("light_xy", 11.5, "mm", "lightening hole position"),
    ("rib_t", 4.0, "mm", "rib thickness (rev B: flush with the socket)"),
    ("rib_h", 8.0, "mm", "rib height under the plate"),
    ("fillet_r", 3.0, "mm", "plate corner radius"),
]


def spreadsheet(doc):
    sh = doc.addObject("Spreadsheet::Sheet", "Params")
    for c, t in zip("ABCD", ("Parameter", "Value", "Unit", "Meaning")):
        sh.set(f"{c}1", t)
    for k, (alias, val, unit, note) in enumerate(PARAMS, 2):
        sh.set(f"A{k}", alias)
        sh.set(f"B{k}", f"={val} mm")
        sh.set(f"C{k}", unit)
        sh.set(f"D{k}", note)
        sh.setAlias(f"B{k}", alias)
    sh.setColumnWidth("A", 110)
    sh.setColumnWidth("D", 260)
    doc.recompute()
    return sh


def origin_plane(body, role):
    return [o for o in body.Origin.OriginFeatures if o.Role == role][0]


def attach(sk, body, role, offset_expr=None):
    sk.AttachmentSupport = [(origin_plane(body, role), "")]
    sk.MapMode = "FlatFace"
    if offset_expr:
        sk.setExpression(".AttachmentOffset.Base.z", offset_expr)


def rect(sk, x0, y0, x1, y1):
    """Closed rectangle with coincident corners, two horizontal and two vertical lines. Returns line ids."""
    pts = [V(x0, y0, 0), V(x1, y0, 0), V(x1, y1, 0), V(x0, y1, 0)]
    ids = [sk.addGeometry(Part.LineSegment(pts[k], pts[(k + 1) % 4]), False) for k in range(4)]
    for k in range(4):
        sk.addConstraint(Sketcher.Constraint("Coincident", ids[k], 2, ids[(k + 1) % 4], 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", ids[0]))
    sk.addConstraint(Sketcher.Constraint("Horizontal", ids[2]))
    sk.addConstraint(Sketcher.Constraint("Vertical", ids[1]))
    sk.addConstraint(Sketcher.Constraint("Vertical", ids[3]))
    return ids


def dim(sk, constraint, expr, name=None):
    k = sk.addConstraint(constraint)
    if name:
        sk.renameConstraint(k, name)
    sk.setExpression(f"Constraints[{k}]", expr)
    return k


def build():
    doc = App.newDocument("motor_mount")
    spreadsheet(doc)
    body = doc.addObject("PartDesign::Body", "MotorMount")
    doc.recompute()

    # 1 the plate: a rectangle on a plane at the socket's top, padded upwards
    sk = body.newObject("Sketcher::SketchObject", "PlateSketch")
    attach(sk, body, "XY_Plane", "Params.tube_d / 2 + Params.wall")
    L = rect(sk, -30, -17, 17, 17)
    dim(sk, Sketcher.Constraint("DistanceX", L[0], 1, L[0], 2, 47), "Params.socket_gap + Params.socket_len + Params.plate / 2", "length")
    dim(sk, Sketcher.Constraint("DistanceY", L[1], 1, L[1], 2, 34), "Params.plate", "width")
    dim(sk, Sketcher.Constraint("DistanceX", -1, 1, L[1], 1, 17), "Params.plate / 2", "front")
    dim(sk, Sketcher.Constraint("DistanceY", L[1], 1, -1, 1, 17), "Params.plate / 2", "side")
    pad = body.newObject("PartDesign::Pad", "Plate")
    pad.Profile = sk
    pad.setExpression("Length", "Params.plate_t")

    # 2 the socket: a U-shaped profile on a cross-section plane, padded back over the tube's end
    sk2 = body.newObject("Sketcher::SketchObject", "SocketSketch")
    attach(sk2, body, "YZ_Plane", "-Params.socket_gap")
    r = 13.0
    a = sk2.addGeometry(Part.ArcOfCircle(Part.Circle(V(0, 0, 0), V(0, 0, 1), r), 3.14159265, 2 * 3.14159265), False)
    l1 = sk2.addGeometry(Part.LineSegment(V(r, 0, 0), V(r, r, 0)), False)
    l2 = sk2.addGeometry(Part.LineSegment(V(r, r, 0), V(-r, r, 0)), False)
    l3 = sk2.addGeometry(Part.LineSegment(V(-r, r, 0), V(-r, 0, 0)), False)
    for c in (("Coincident", a, 3, -1, 1), ("Coincident", a, 2, l1, 1), ("Coincident", l1, 2, l2, 1),
              ("Coincident", l2, 2, l3, 1), ("Coincident", l3, 2, a, 1), ("Vertical", l1), ("Vertical", l3),
              ("Horizontal", l2), ("PointOnObject", a, 1, -1), ("PointOnObject", a, 2, -1)):
        sk2.addConstraint(Sketcher.Constraint(*c))
    dim(sk2, Sketcher.Constraint("Radius", a, r), "Params.tube_d / 2 + Params.wall", "socket_r")
    dim(sk2, Sketcher.Constraint("DistanceY", -1, 1, l2, 1, r), "Params.tube_d / 2 + Params.wall", "socket_top")
    sock = body.newObject("PartDesign::Pad", "Socket")
    sock.Profile = sk2
    sock.setExpression("Length", "Params.socket_len")
    sock.Reversed = True

    # 3 the bore for the tube, stopping 2 mm short of the socket's outer end
    sk3 = body.newObject("Sketcher::SketchObject", "BoreSketch")
    attach(sk3, body, "YZ_Plane", "-Params.socket_gap - 2 mm")
    c = sk3.addGeometry(Part.Circle(V(0, 0, 0), V(0, 0, 1), 10.0), False)
    sk3.addConstraint(Sketcher.Constraint("Coincident", c, 3, -1, 1))
    dim(sk3, Sketcher.Constraint("Diameter", c, 20.0), "Params.tube_d", "bore")
    bore = body.newObject("PartDesign::Pocket", "Bore")
    bore.Profile = sk3
    bore.Type = "ThroughAll"

    # 4 a rib under one edge of the plate, then Mirrored to the other edge
    sk4 = body.newObject("Sketcher::SketchObject", "RibSketch")
    attach(sk4, body, "XZ_Plane", "Params.plate / 2 - Params.rib_t / 2")
    R = rect(sk4, -15, 5, 17, 13)
    dim(sk4, Sketcher.Constraint("DistanceX", R[0], 1, R[0], 2, 32), "Params.socket_gap + 1 mm + Params.plate / 2", "rib_len")
    dim(sk4, Sketcher.Constraint("DistanceY", R[1], 1, R[1], 2, 8), "Params.rib_h", "rib_h")
    dim(sk4, Sketcher.Constraint("DistanceX", -1, 1, R[1], 1, 17), "Params.plate / 2", "rib_end")
    dim(sk4, Sketcher.Constraint("DistanceY", -1, 1, R[2], 2, 13), "Params.tube_d / 2 + Params.wall", "rib_top")
    rib = body.newObject("PartDesign::Pad", "Rib")
    rib.Profile = sk4
    rib.SideType = "Symmetric"
    rib.setExpression("Length", "Params.rib_t")
    doc.recompute()
    mir = body.newObject("PartDesign::Mirrored", "Ribs")
    mir.Originals = [rib]
    mir.MirrorPlane = (origin_plane(body, "XZ_Plane"), [""])
    body.Tip = mir                                   # later features build on the mirrored ribs
    doc.recompute()

    # 5 motor holes (16 x 19 mm), the shaft hole and four lightening holes, pocketed through the plate
    sk5 = body.newObject("Sketcher::SketchObject", "HolesSketch")
    attach(sk5, body, "XY_Plane", "Params.tube_d / 2 + Params.wall + Params.plate_t")
    circ = lambda x, y, d: sk5.addGeometry(Part.Circle(V(x, y, 0), V(0, 0, 1), d / 2), False)  # noqa: E731
    cc = circ(0, 0, 8)
    sk5.addConstraint(Sketcher.Constraint("Coincident", cc, 3, -1, 1))
    dim(sk5, Sketcher.Constraint("Diameter", cc, 8), "Params.centre_d", "centre")
    h1, h2, h3, h4 = circ(8, 0, 3.2), circ(-8, 0, 3.2), circ(0, 9.5, 3.2), circ(0, -9.5, 3.2)
    sk5.addConstraint(Sketcher.Constraint("PointOnObject", h1, 3, -1))
    dim(sk5, Sketcher.Constraint("DistanceX", -1, 1, h1, 3, 8), "Params.hole_a / 2", "hole_a")
    dim(sk5, Sketcher.Constraint("Diameter", h1, 3.2), "Params.hole_d", "hole_d")
    sk5.addConstraint(Sketcher.Constraint("Symmetric", h1, 3, h2, 3, -2))
    sk5.addConstraint(Sketcher.Constraint("Equal", h1, h2))
    sk5.addConstraint(Sketcher.Constraint("PointOnObject", h3, 3, -2))
    dim(sk5, Sketcher.Constraint("DistanceY", -1, 1, h3, 3, 9.5), "Params.hole_b / 2", "hole_b")
    sk5.addConstraint(Sketcher.Constraint("Equal", h1, h3))
    sk5.addConstraint(Sketcher.Constraint("Symmetric", h3, 3, h4, 3, -1))
    sk5.addConstraint(Sketcher.Constraint("Equal", h1, h4))
    g1, g2, g3, g4 = (circ(11.5, 11.5, 6), circ(-11.5, 11.5, 6), circ(-11.5, -11.5, 6), circ(11.5, -11.5, 6))
    dim(sk5, Sketcher.Constraint("DistanceX", -1, 1, g1, 3, 11.5), "Params.light_xy", "light_x")
    dim(sk5, Sketcher.Constraint("DistanceY", -1, 1, g1, 3, 11.5), "Params.light_xy", "light_y")
    dim(sk5, Sketcher.Constraint("Diameter", g1, 6), "Params.light_d", "light_d")
    sk5.addConstraint(Sketcher.Constraint("Symmetric", g1, 3, g2, 3, -2))
    sk5.addConstraint(Sketcher.Constraint("Symmetric", g1, 3, g4, 3, -1))
    sk5.addConstraint(Sketcher.Constraint("Symmetric", g1, 3, g3, 3, -1, 1))
    for g in (g2, g3, g4):
        sk5.addConstraint(Sketcher.Constraint("Equal", g1, g))
    holes = body.newObject("PartDesign::Pocket", "Holes")
    holes.Profile = sk5
    holes.Type = "ThroughAll"
    doc.recompute()

    # 6 round the plate's four outer corners (found by position, since edge numbers can change)
    sh = holes.Shape
    zt = 13.0
    names = []
    for k, e in enumerate(sh.Edges, 1):
        p0, p1 = e.Vertexes[0].Point, e.Vertexes[-1].Point
        if (abs(p0.x - p1.x) < 1e-6 and abs(p0.y - p1.y) < 1e-6 and abs(abs(p0.y) - 17) < 1e-6
                and min(abs(p0.x - 17), abs(p0.x + 30)) < 1e-6 and max(p0.z, p1.z) > zt + 1):
            names.append(f"Edge{k}")
    fil = body.newObject("PartDesign::Fillet", "Corners")
    fil.Base = (holes, names)
    fil.setExpression("Radius", "Params.fillet_r")
    doc.recompute()
    # as in the FreeCAD window: only the last feature (the Tip) is shown; sketches and origin hidden
    for o in body.Group + body.Origin.OriginFeatures + [body.Origin]:
        o.Visibility = o is body.Tip
    return doc, body, [sk, sk2, sk3, sk4, sk5]


def main():
    os.makedirs(OUT, exist_ok=True)
    doc, body, sketches = build()
    for s in sketches:
        ok = s.solve() == 0
        print(f"{s.Name:13s} solved {ok}, fully constrained: {getattr(s, 'FullyConstrained', '?')}")
    vol = body.Shape.Volume
    print(f"motor mount volume {vol / 1000:.2f} cm^3; valid solid {body.Shape.isValid()}; "
          f"features: {', '.join(f.Name for f in body.Group if not f.Name.endswith('Sketch'))}")
    path = os.path.join(OUT, "motor_mount.FCStd")
    if os.path.exists(path):
        os.remove(path)
    doc.saveAs(path)
    print("written", path)


main()
